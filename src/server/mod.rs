//! The protocol server and the adapter's own size limits. INFO reports the
//! limits (adapter-protocol sec 5). The protocol server is chip-agnostic. It
//! connects the pipe's records to the engine.
//!
//! The server is sans-io. The chip (or a test) gives `on_pipe` the position
//! of the bytes that the pipe received and that the server has not taken
//! yet. The position is in the engine's frame store. The server builds
//! records in the room that a [`RecordSink`] gives. No code in this module
//! knows about USB. The engine sends the frame of a bus request from the
//! bytes of the request itself.

use core::ops::Range;

use osc_adapter_protocol::code::{BusMode, ErrorCode, Features};
use osc_adapter_protocol::envelope::{self, HEADER, SEQ_NONE};
use osc_adapter_protocol::kind::{self, Class};
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::response::{self, TbHead};
use osc_adapter_protocol::result::{BusState, Diag, Info, RailState};
use osc_adapter_protocol::{DecodeError, EncodeError};

use osc_bus_controller::engine::{
    BusController, Event, MAX_TB_PAYLOAD, Span, StagedCommand, SubmitError,
};
#[cfg(feature = "instrument")]
use osc_bus_controller::traits::InstrumentProviders;
use osc_bus_controller::traits::{Deadline, FrameStore, Providers};
use osc_protocol::wire::Opcode;

use crate::records::REQUEST_BUFFER_LEN;

mod engine;
#[cfg(test)]
mod tests;
#[cfg_attr(not(feature = "instrument"), path = "wire_stub.rs")]
mod wire;

use engine::Order;

pub use crate::records::{MAX_REQUEST, MAX_RESPONSE, RecordSink};
/// The most entries of each polarity in one edge drain. With this cap the
/// result fits in the largest response.
pub const DRAIN_MAX: usize = 64;
// A tinyboot FRAME at the largest data fits a response.
const _: () = assert!(HEADER + 1 + 6 + MAX_TB_PAYLOAD <= MAX_RESPONSE);

/// Returns the length of a record built in a sink's room. For a record that
/// did not fit it returns 0, which queues nothing. Every record fits in
/// [`MAX_RESPONSE`] bytes, so the 0 does not occur.
fn built(record: Result<usize, EncodeError>) -> usize {
    record.unwrap_or(0)
}

/// An action a request asks of the chip, which the engine does not serve.
/// The server answers the request on the pipe, and the port takes the
/// action from [`ProtocolServer::take_adapter_request`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum AdapterRequest {
    /// Hand the adapter to its own update loader (ADAPTER_IAP). The port
    /// flushes the pipe, so that the request's DONE reaches the client, and
    /// then enters the chip's loader, which does not return.
    EnterLoader,
    /// Drive the target power rails to this absolute state. A rail the board
    /// lacks ([`Rails::present`]) is always false.
    SetRails {
        /// The 3V3 rail is on.
        v3v3: bool,
        /// The 5V rail is on.
        v5: bool,
    },
}

/// The board's target power rails, in the bits of the RAILS request. Bit 0
/// is 3V3 and bit 1 is 5V (adapter-protocol sec 5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rails {
    /// The rails the board has. A RAILS request leaves the others off.
    pub present: u8,
    /// The rails the board turns on at boot, before any request.
    pub boot: u8,
}

/// The bus request the engine is working on.
#[derive(Debug, Clone, Copy)]
struct Active {
    seq: u16,
    kind: u8,
    /// The request is a group read. A FRAME's slot is then its list
    /// position, as the engine numbers it. Every other request numbers the
    /// FRAMEs it sends.
    chain: bool,
    /// The slot of the next FRAME, outside a chain.
    next_slot: u8,
    /// Replies the engine counted whose FRAME was not sent, because the ring
    /// overran the payload before its copy.
    lost: u16,
}

impl Active {
    fn new(seq: u16, kind: u8, chain: bool) -> Self {
        Self {
            seq,
            kind,
            chain,
            next_slot: 0,
            lost: 0,
        }
    }
}

/// The header fields of the request being served.
#[derive(Debug, Clone, Copy)]
struct RequestHead {
    kind: u8,
    seq: u16,
    class: Class,
    /// Bytes follow the request, or the buffer ends behind it, so the
    /// frame's CRC cannot go in the two bytes behind the request.
    followed: bool,
}

/// The server is the only writer of the rails after boot, so a masked RAILS
/// request is merged into `rails`. Each chip request is a flag of its own,
/// because one call may answer both before the chip takes either.
#[derive(Debug)]
struct AdapterState {
    /// `rails` changed since the chip last took a `SetRails`.
    rails_dirty: bool,
    enter_loader: bool,
    rails: u8,
    rails_present: u8,
    diag: Diag,
    uptime_ticks: u64,
}

/// The adapter's side of the OSC adapter protocol. It serves the requests
/// the pipe receives, drives the bus engine and turns its events into
/// records.
///
/// # Main loop
///
/// The bus engine also runs in the chip's interrupts, so the port masks
/// the engine's interrupts for the whole of every call that takes `bus`.
/// One pass of the main loop runs these steps in this order:
///
/// 1. Call [`Pipe::poll`]. When [`Pipe::take_new_session`] returns true,
///    call [`reset_session`](Self::reset_session).
/// 2. Call [`Pipe::receive`] with a closure that calls
///    [`set_uptime_ticks`](Self::set_uptime_ticks) and then
///    [`on_pipe`](Self::on_pipe).
/// 3. Call [`take_adapter_request`](Self::take_adapter_request). For
///    [`AdapterRequest::EnterLoader`], call [`Pipe::flush`] and then enter
///    the loader.
/// 4. Call [`pump`](Self::pump) with [`Pipe::sink`], then
///    [`Pipe::send_packet`].
///
/// [`Pipe::poll`]: crate::pipe::Pipe::poll
/// [`Pipe::take_new_session`]: crate::pipe::Pipe::take_new_session
/// [`Pipe::receive`]: crate::pipe::Pipe::receive
/// [`Pipe::flush`]: crate::pipe::Pipe::flush
/// [`Pipe::sink`]: crate::pipe::Pipe::sink
/// [`Pipe::send_packet`]: crate::pipe::Pipe::send_packet
#[derive(Debug)]
pub struct ProtocolServer {
    /// A framing breach (adapter-protocol sec 3.5) or an accepted
    /// ADAPTER_IAP ended the stream. The DONE of an ADAPTER_IAP is the last
    /// record (adapter-protocol sec 5.3). The server ignores every pipe byte
    /// until the next session.
    ended: bool,
    features: u16,
    /// The bus mode (adapter-protocol sec 6). It is osc until a SET_BUS
    /// changes it.
    mode: BusMode,
    active: Option<Active>,
    adapter: AdapterState,
}

impl ProtocolServer {
    /// Returns a server for a board with `features` and `rails`.
    ///
    /// `features` holds the `u16` bits of [`Features`] for what the board
    /// has: [`Features::RAILS`], [`Features::ADAPTER_IAP`] and
    /// [`Features::TINYBOOT`]. INFO reports them. The server drops every
    /// other bit, including [`Features::INSTRUMENT`]. INFO reports
    /// INSTRUMENT when the port calls `on_pipe_instrumented`, which the
    /// `instrument` cargo feature adds.
    /// `rails` is the board's rails and their state at boot, which RAILS
    /// reports until a request changes it.
    pub fn new(features: u16, rails: Rails) -> Self {
        Self {
            ended: false,
            features: features & (Features::RAILS | Features::ADAPTER_IAP | Features::TINYBOOT),
            mode: BusMode::Osc,
            active: None,
            adapter: AdapterState {
                rails_dirty: false,
                enter_loader: false,
                rails: rails.boot & rails.present,
                rails_present: rails.present,
                diag: Diag::default(),
                uptime_ticks: 0,
            },
        }
    }

    /// Stores the chip's boot diagnostics, which every INFO carries. INFO
    /// takes its `uptime_ms` from [`set_uptime_ticks`](Self::set_uptime_ticks)
    /// and not from `diag`.
    pub fn set_diag(&mut self, diag: Diag) {
        self.adapter.diag = diag;
    }

    /// Sets the chip's time since boot, in ticks of the engine's `Deadline`
    /// at full width (the engine's u32 tick count wraps in minutes). INFO
    /// reports it as `uptime_ms`. The port sets it before every
    /// [`on_pipe`](Self::on_pipe) (see [the main
    /// loop](ProtocolServer#main-loop)), or INFO reports a stale uptime.
    pub fn set_uptime_ticks(&mut self, ticks: u64) {
        self.adapter.uptime_ticks = ticks;
    }

    /// Takes the next adapter request, if any. Its answer is already in the
    /// sink.
    ///
    /// One call takes one request, and the rails come before the loader. A
    /// request not taken waits for the next call. One `on_pipe` call can
    /// answer a RAILS and an ADAPTER_IAP, and [`Pipe::receive`] does not
    /// call `on_pipe` again when no bytes arrive. Thus the port calls this on
    /// every pass of the main loop, after the receive (see [the main
    /// loop](ProtocolServer#main-loop)), and not only after a receive that
    /// took bytes.
    ///
    /// [`Pipe::receive`]: crate::pipe::Pipe::receive
    pub fn take_adapter_request(&mut self) -> Option<AdapterRequest> {
        let a = &mut self.adapter;
        if core::mem::take(&mut a.rails_dirty) {
            Some(AdapterRequest::SetRails {
                v3v3: a.rails & 1 != 0,
                v5: a.rails & 2 != 0,
            })
        } else if core::mem::take(&mut a.enter_loader) {
            Some(AdapterRequest::EnterLoader)
        } else {
            None
        }
    }

    /// Starts a new host session (adapter-protocol sec 2). Cancels the bus
    /// request still running, so the new session finds the bus free and in
    /// osc mode. The cancel sets a bus rate that is not an osc rate back to
    /// 500000. The pipe drops the old session's records and requests
    /// itself.
    ///
    /// The rails, the diagnostics, the uptime, the osc bus rate and the
    /// response deadline (OSC_DEADLINE) belong to the bus and not to the
    /// session. They stay as they are. An adapter request that the port has
    /// not taken yet also stays: the server answered it in the old session,
    /// and the port still acts on it.
    ///
    /// The port masks the engine's interrupts for the call (see [the main
    /// loop](ProtocolServer#main-loop)).
    pub fn reset_session<P: Providers>(&mut self, bus: &mut BusController<P>) {
        self.ended = false;
        self.active = None;
        self.mode = BusMode::Osc;
        bus.cancel();
    }

    /// Serves the whole requests at the front of `bytes`. Returns how many
    /// bytes it took and the bytes of the frame store that the bus still
    /// sends from. The pipe must not write over those bytes. The closure of
    /// [`Pipe::receive`] returns this pair. `bytes` is the position of the
    /// pipe's bytes that the server has not taken yet. The position is in
    /// the bus's frame store, and the bytes are in the order the pipe
    /// received them. The server parses them in place. Each request drives
    /// the engine and writes its answer into `sink`. The server takes a
    /// request only while `sink` has room for its answer (adapter-protocol
    /// sec 3). The server stops before a request that the sink has no room
    /// for, or before a request whose rest has not arrived. The caller then
    /// offers the bytes that are left again, with the rest of the request
    /// behind them. After a framing breach or an accepted ADAPTER_IAP, the
    /// server takes and ignores every byte.
    ///
    /// The port masks the engine's interrupts for the whole call, not for
    /// each request, so that a CAL train starts only after the call has
    /// served the rest of the OUT packet (adapter-protocol sec 11.5). See
    /// [the main loop](ProtocolServer#main-loop).
    ///
    /// The engine sends a bus request's frame from the request's own bytes.
    /// The CRC goes in the two bytes behind the request when nothing follows
    /// it in `bytes`.
    ///
    /// The bus's frame store is the pipe's request buffer, so a port whose
    /// [`FrameStore::LEN`] is not [`REQUEST_BUFFER_LEN`] does not build:
    ///
    /// ```compile_fail
    /// # use core::ops::Range;
    /// # use osc_adapter_core::server::{ProtocolServer, Rails, RecordSink};
    /// # use osc_bus_controller::engine::BusController;
    /// # use osc_bus_controller::testutil::{FakeBaud, FakeDeadline, FakeRing, FakeStore, FakeWire};
    /// # use osc_bus_controller::traits::{FrameStore, Providers};
    /// # use osc_servo_abi::baud::BaudRate;
    /// struct HalfStore(FakeStore);
    /// impl FrameStore for HalfStore {
    ///     const LEN: usize = 1024;
    ///     fn bytes(&mut self, range: Range<usize>) -> &mut [u8] {
    ///         self.0.bytes(range)
    ///     }
    /// }
    /// # struct Port;
    /// # impl Providers for Port {
    /// #     type Ring = FakeRing;
    /// #     type Deadline = FakeDeadline;
    /// #     type Tx = FakeWire;
    /// #     type Baud = FakeBaud;
    /// #     type Store = HalfStore;
    /// # }
    /// # struct Sink;
    /// # impl RecordSink for Sink {
    /// #     fn record(&mut self, _: impl FnOnce(&mut [u8]) -> usize) -> bool {
    /// #         false
    /// #     }
    /// # }
    /// # let (store, ring) = (FakeStore::new(), FakeRing::new());
    /// # let wire = FakeWire::new(&store, &ring);
    /// # let mut bus = BusController::<Port>::new(
    /// #     ring,
    /// #     FakeDeadline::new(),
    /// #     wire,
    /// #     FakeBaud::default(),
    /// #     HalfStore(store),
    /// #     BaudRate::B1000000,
    /// # );
    /// let mut server = ProtocolServer::new(0, Rails { present: 0, boot: 0 });
    /// server.on_pipe(0..0, &mut bus, &mut Sink);
    /// ```
    ///
    /// This entry point answers the instrument requests UNSUPPORTED, and
    /// INFO does not report the INSTRUMENT feature. `on_pipe_instrumented`
    /// serves those requests.
    ///
    /// [`FrameStore::LEN`]: osc_bus_controller::traits::FrameStore::LEN
    /// [`REQUEST_BUFFER_LEN`]: crate::pipe::REQUEST_BUFFER_LEN
    /// [`Pipe::receive`]: crate::pipe::Pipe::receive
    pub fn on_pipe<P: Providers>(
        &mut self,
        bytes: Range<usize>,
        bus: &mut BusController<P>,
        sink: &mut impl RecordSink,
    ) -> (usize, Option<Range<usize>>) {
        self.serve::<P, Plain>(bytes, bus, sink)
    }

    /// [`on_pipe`](Self::on_pipe) for a port whose engine providers also
    /// implement [`InstrumentProviders`]. It also serves the instrument
    /// requests (adapter-protocol sec 9), and INFO reports the INSTRUMENT
    /// feature. The engine's interrupts stay masked for the whole call, as
    /// for `on_pipe`.
    #[cfg(feature = "instrument")]
    pub fn on_pipe_instrumented<P: InstrumentProviders>(
        &mut self,
        bytes: Range<usize>,
        bus: &mut BusController<P>,
        sink: &mut impl RecordSink,
    ) -> (usize, Option<Range<usize>>) {
        self.serve::<P, Instrumented>(bytes, bus, sink)
    }

    fn serve<P: Providers, E: Entry<P>>(
        &mut self,
        bytes: Range<usize>,
        bus: &mut BusController<P>,
        sink: &mut impl RecordSink,
    ) -> (usize, Option<Range<usize>>) {
        const { assert!(<P::Store as FrameStore>::LEN == REQUEST_BUFFER_LEN) }
        let mut at = bytes.start;
        while at < bytes.end && !self.ended {
            let mut n = 0;
            if !sink.record(|out| {
                let (taken, record) = self.take::<P, E>(at..bytes.end, bus, out);
                n = taken;
                record
            }) {
                break;
            }
            if n == 0 {
                break;
            }
            at += n;
        }
        let taken = if self.ended {
            bytes.len()
        } else {
            at - bytes.start
        };
        (taken, bus.held().map(|h| h.at..h.end()))
    }

    /// Builds the records of the engine's events while `sink` has room. The
    /// main loop can call it at any time, with the engine's interrupts
    /// masked for the call (see [the main loop](ProtocolServer#main-loop)).
    pub fn pump<P: Providers>(&mut self, bus: &mut BusController<P>, sink: &mut impl RecordSink) {
        let mut idle = false;
        while !idle && sink.record(|out| self.pump_one(bus, out, &mut idle)) {}
    }

    /// Builds the record of the next engine event in `out` and returns its
    /// length. Sets `idle` when no event waits. An event no request owns
    /// builds nothing (adapter-protocol sec 3), and neither does a reply
    /// whose payload the receive ring overran before the copy. The exchange
    /// result counts such a reply in `laps` and not in `frames`.
    fn pump_one<P: Providers>(
        &mut self,
        bus: &mut BusController<P>,
        out: &mut [u8],
        idle: &mut bool,
    ) -> usize {
        let Some(event) = bus.poll() else {
            *idle = true;
            return 0;
        };
        let Some(a) = self.active else {
            return 0;
        };
        built(match event {
            Event::Status {
                slot,
                id,
                inst,
                payload,
            } => {
                let n = payload.len();
                let copied = response::osc_frame_room(out, n)
                    .is_ok_and(|room| payload.copy_to(room).is_ok());
                let Some(slot) = self.frame_slot(copied, slot) else {
                    return 0;
                };
                response::osc_frame_seal(out, a.seq, slot, id.as_byte(), inst.as_byte(), n)
            }
            Event::TbFrame {
                slot,
                cmd,
                status,
                addr,
                flags,
                data,
            } => {
                let head = TbHead {
                    cmd,
                    status,
                    addr,
                    flags,
                };
                let n = data.len();
                let copied =
                    response::tb_frame_room(out, n).is_ok_and(|room| data.copy_to(room).is_ok());
                let Some(slot) = self.frame_slot(copied, slot) else {
                    return 0;
                };
                response::tb_frame_seal(out, a.seq, slot, head, n)
            }
            Event::Done(t) => {
                self.active = None;
                match a.kind {
                    kind::SET_BUS => {
                        let mut state = BusState::default();
                        state.mode = self.mode;
                        state.bps = bus.bps();
                        response::done(out, a.seq, a.kind, &state)
                    }
                    kind::OSC_DEADLINE => response::done(out, a.seq, a.kind, &()),
                    _ => response::done(out, a.seq, a.kind, &engine::exchange_of(&t, &a)),
                }
            }
            Event::WireDone { tick } => {
                self.active = None;
                return wire::released(out, a.seq, a.kind, tick);
            }
            _ => return 0,
        })
    }

    /// Counts a reply of the active request and returns the slot that a sent
    /// FRAME carries. `copied` is false for a reply whose FRAME is not sent.
    fn frame_slot(&mut self, copied: bool, engine_slot: u8) -> Option<u8> {
        let a = self.active.as_mut()?;
        if !copied {
            a.lost = a.lost.saturating_add(1);
            None
        } else if a.chain {
            Some(engine_slot)
        } else {
            let slot = a.next_slot;
            a.next_slot = slot.wrapping_add(1);
            Some(slot)
        }
    }

    /// Serves the request at the front of `bytes` if it is whole. Returns
    /// the bytes it took (0 while the request is not whole) and the length
    /// of the record built in `out` (0 for none).
    fn take<P: Providers, E: Entry<P>>(
        &mut self,
        bytes: Range<usize>,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> (usize, usize) {
        let avail = bytes.len();
        let features = self.features | E::INSTRUMENT;
        // The request is parsed in place and named by its position, so the
        // borrow of the store ends before the bus is used.
        let (kind, seq, len, admitted) = {
            // The pipe offers no byte of the held frame. If it did, that byte
            // would wait here until the wire is released.
            let Ok(b) = bus.store(bytes.clone()) else {
                return (0, 0);
            };
            let (rec, len) = match envelope::split(b, MAX_REQUEST) {
                Ok(Some(r)) => r,
                Ok(None) => return (0, 0),
                Err(_) => return (2, self.breach(out)),
            };
            if rec.seq == SEQ_NONE {
                return (len, self.breach(out));
            }
            let body = bytes.start + HEADER;
            let admitted = kind::admit(rec.kind, Features(features), self.mode).and_then(|k| {
                let r = Request::parse(rec.kind, rec.body).map_err(DecodeError::code)?;
                let tail = r.tail().map_or(Span { at: body, len: 0 }, |t| Span {
                    at: body + t.at,
                    len: t.bytes.len(),
                });
                let order = engine::to_engine::<P::Deadline>(&r, tail, features)?;
                Ok((k.class, order))
            });
            (rec.kind, rec.seq, len, admitted)
        };
        let (class, order) = match admitted {
            Ok(a) => a,
            Err(code) => return (len, error(out, seq, kind, code)),
        };
        // With nothing behind the request the CRC goes behind it, so the
        // store needs the room.
        let followed = len < avail || bytes.start + len + 2 > REQUEST_BUFFER_LEN;
        let head = RequestHead {
            kind,
            seq,
            class,
            followed,
        };
        let record = self.request::<P, E>(head, order, bus, out);
        (len, record)
    }

    /// Answers a framing breach and ignores the stream until the next
    /// session.
    fn breach(&mut self, out: &mut [u8]) -> usize {
        self.ended = true;
        built(response::framing(out))
    }

    /// Serves one admitted request whose body parsed. Returns the length of
    /// the answer built in `out`, or 0 when the answer comes later.
    fn request<P: Providers, E: Entry<P>>(
        &mut self,
        head: RequestHead,
        order: Order,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> usize {
        let RequestHead {
            kind,
            seq,
            class,
            followed,
        } = head;
        if class == Class::Bus && bus.busy() {
            return error(out, seq, kind, ErrorCode::Busy);
        }
        match order {
            Order::Info => {
                let ticks_per_ms = P::Deadline::TICKS_PER_US as u64 * 1_000;
                let mut info = Info::default();
                info.features = Features(self.features | E::INSTRUMENT);
                info.ticks_per_us = P::Deadline::TICKS_PER_US;
                info.max_request = MAX_REQUEST as u16;
                info.max_response = MAX_RESPONSE as u16;
                info.max_tb_payload = if self.features & Features::TINYBOOT != 0 {
                    MAX_TB_PAYLOAD as u16
                } else {
                    0
                };
                info.mode = self.mode;
                info.bps = bus.bps();
                info.deadline_us = bus.response_deadline_us();
                info.diag = self.adapter.diag;
                info.diag.uptime_ms = (self.adapter.uptime_ticks / ticks_per_ms) as u32;
                built(response::done(out, seq, kind, &info))
            }
            Order::Rails { state, mask } => {
                let a = &mut self.adapter;
                let mask = mask & a.rails_present;
                a.rails = (a.rails & !mask) | (state & mask);
                a.rails_dirty |= mask != 0;
                let mut rails = RailState::default();
                rails.0 = a.rails;
                built(response::done(out, seq, kind, &rails))
            }
            Order::AdapterIap => {
                self.adapter.enter_loader = true;
                self.ended = true;
                built(response::done(out, seq, kind, &()))
            }
            Order::SetBus { mode, bps } => {
                let req = match engine::bus_baud(mode, bps) {
                    Ok(req) => req,
                    Err(code) => return error(out, seq, kind, code),
                };
                let record = self.submit(seq, kind, req, bus, out);
                if record == 0 {
                    self.mode = mode;
                }
                record
            }
            Order::Engine(req) => {
                let req = if followed {
                    engine::make_room(req, bus)
                } else {
                    Ok(req)
                };
                match req {
                    Ok(req) => self.submit(seq, kind, req, bus, out),
                    Err(_) => error(out, seq, kind, ErrorCode::Busy),
                }
            }
            Order::Wire(op) => {
                let record = E::wire(op, kind, seq, bus, out);
                if record == 0 {
                    self.active = Some(Active::new(seq, kind, false));
                }
                record
            }
        }
    }

    /// Returns the length of the ERROR built in `out`, or 0 when the engine
    /// took the command.
    fn submit<P: Providers>(
        &mut self,
        seq: u16,
        kind: u8,
        req: StagedCommand,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> usize {
        let chain = matches!(req, StagedCommand::Exchange { inst, .. } if inst.opcode() == Some(Opcode::Gread));
        let code = match bus.submit(req) {
            Ok(()) => {
                self.active = Some(Active::new(seq, kind, chain));
                return 0;
            }
            Err(SubmitError::Busy) => ErrorCode::Busy,
            Err(SubmitError::Invalid(r)) => engine::invalid_code(r),
            Err(_) => ErrorCode::Malformed,
        };
        error(out, seq, kind, code)
    }
}

/// How an entry point of the server serves the instrument requests.
trait Entry<P: Providers> {
    /// `Features::INSTRUMENT` for an entry that serves them, else 0.
    const INSTRUMENT: u16;

    /// Serves an instrument request. See [`wire::handle`].
    fn wire(op: wire::Op, kind: u8, seq: u16, bus: &mut BusController<P>, out: &mut [u8]) -> usize;
}

/// The entry of [`ProtocolServer::on_pipe`], which serves no instrument
/// requests.
struct Plain;

impl<P: Providers> Entry<P> for Plain {
    const INSTRUMENT: u16 = 0;

    // Without the INSTRUMENT bit `kind::admit` refuses every instrument kind
    // before an order is made, so no op reaches here.
    fn wire(_: wire::Op, kind: u8, seq: u16, _: &mut BusController<P>, out: &mut [u8]) -> usize {
        error(out, seq, kind, ErrorCode::Unsupported)
    }
}

/// The entry of [`ProtocolServer::on_pipe_instrumented`].
#[cfg(feature = "instrument")]
struct Instrumented;

#[cfg(feature = "instrument")]
impl<P: InstrumentProviders> Entry<P> for Instrumented {
    const INSTRUMENT: u16 = Features::INSTRUMENT;

    fn wire(op: wire::Op, kind: u8, seq: u16, bus: &mut BusController<P>, out: &mut [u8]) -> usize {
        wire::handle(op, kind, seq, bus, out)
    }
}

/// Builds an ERROR in `out` and returns its length.
fn error(out: &mut [u8], seq: u16, kind: u8, code: ErrorCode) -> usize {
    built(response::error(out, seq, kind, code))
}
