//! The protocol server: the chip-agnostic server that bridges pipe records
//! to the engine, and the adapter's own size limits, which INFO reports
//! (adapter-protocol sec 5). Pipe bytes in, engine commands down, engine
//! events up, records out. Sans-io: the chip (or a test) offers `on_pipe`
//! where the bytes the carrier received and not yet taken are in the
//! engine's frame store, and the server builds records in the slots of a
//! [`RecordSink`]; nothing here knows about USB. A bus request's frame is
//! sent from the bytes of the request itself.
//! Depends on the bus engine; the engine never depends on this.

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
/// Per-polarity entry cap on one edge drain: the result stays inside the
/// largest response.
pub const DRAIN_MAX: usize = 64;
// A tinyboot FRAME at the largest data fits a response.
const _: () = assert!(HEADER + 1 + 6 + MAX_TB_PAYLOAD <= MAX_RESPONSE);

/// Returns the length of a record built in a sink's room, or 0, which
/// queues nothing, for a record that did not fit. Every record fits in
/// [`MAX_RESPONSE`] bytes, so the 0 does not occur.
fn built(record: Result<usize, EncodeError>) -> usize {
    record.unwrap_or(0)
}

/// An adapter-level action a request asked for: nothing the engine serves,
/// everything the chip must. The server queues it (answering on the pipe);
/// the chip drains via [`ProtocolServer::take_adapter_request`] and acts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum AdapterRequest {
    /// Hand the adapter to its own update loader (ADAPTER_IAP): flush the
    /// pipe, so the request's DONE reaches the client, then enter the
    /// chip's loader, which does not return.
    EnterLoader,
    /// Drive the DUT power rails to this absolute state. A rail the board
    /// lacks ([`Rails::present`]) is always false.
    SetRails {
        /// The 3V3 rail is on.
        v3v3: bool,
        /// The 5V rail is on.
        v5: bool,
    },
}

/// The board's target power rails, in the bits of the RAILS request: bit 0
/// is 3V3, bit 1 is 5V (adapter-protocol sec 5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rails {
    /// The rails the board has. A RAILS request leaves the others off.
    pub present: u8,
    /// The rails the board turns on at boot, before any request.
    pub boot: u8,
}

/// The bus request the engine is working on: its DONE echoes the kind and
/// takes the kind's result layout.
#[derive(Debug, Clone, Copy)]
struct Active {
    seq: u16,
    kind: u8,
    /// A group read: a FRAME's slot is its list position, as the engine
    /// numbers it. Every other request numbers the FRAMEs it sends.
    chain: bool,
    /// The slot of the next FRAME, outside a chain.
    next_slot: u8,
    /// Replies the engine counted whose FRAME was not sent: the ring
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

/// Adapter-level state the server owns: the chip requests not yet taken
/// plus the rails mirror (the server is the rails' only writer after boot,
/// so masked sets compose against it). Each request is a flag of its own,
/// because one delivery may answer both before the chip takes either.
#[derive(Debug)]
struct AdapterState {
    /// The mirror changed since the chip last took a `SetRails`.
    rails_dirty: bool,
    enter_loader: bool,
    rails: u8,
    rails_present: u8,
    diag: Diag,
    uptime_ticks: u64,
}

/// The adapter's side of the OSC adapter protocol: it serves the requests
/// the pipe receives, drives the bus engine and turns its events into
/// records.
#[derive(Debug)]
pub struct ProtocolServer {
    /// A framing breach (adapter-protocol sec 3.5) or an accepted
    /// ADAPTER_IAP, whose DONE is the last record (adapter-protocol
    /// sec 5.3), ended the stream: every pipe byte is ignored until the next
    /// session.
    ended: bool,
    features: u16,
    /// The bus mode (adapter-protocol sec 6), osc until a SET_BUS moves it.
    mode: BusMode,
    active: Option<Active>,
    adapter: AdapterState,
}

impl ProtocolServer {
    /// `features`: what the chip has (`Features::RAILS`,
    /// `Features::ADAPTER_IAP`, `Features::TINYBOOT`).
    /// The server drops any bit it has no handler for. INFO reports
    /// `Features::INSTRUMENT` when the server is driven through
    /// `on_pipe_instrumented`. `rails` is the board's rails and their state
    /// at boot, which RAILS reports until a request changes it.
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

    /// Install the chip's boot diagnostics; every INFO carries them.
    pub fn set_diag(&mut self, diag: Diag) {
        self.adapter.diag = diag;
    }

    /// The chip's time since boot on the full-width `Deadline` tick count
    /// (the engine's u32 domain wraps in minutes). Refreshed ahead of
    /// `on_pipe`; INFO reports it as `uptime_ms`.
    pub fn set_uptime_ticks(&mut self, ticks: u64) {
        self.adapter.uptime_ticks = ticks;
    }

    /// Drain a pending adapter-level request, if any. The chip polls this
    /// after `on_pipe`; the matching response is already in the sink. The
    /// rails come before the loader, which does not return.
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

    /// A new host session opened on the pipe (adapter-protocol sec 2):
    /// cancel the outstanding op, so the new session finds the bus free and
    /// in osc mode (the cancel returns a non-osc rate to 500000). The
    /// carrier drops its own unsent bytes and the start of a request it
    /// holds.
    /// Adapter state (rails, diag, uptime) and the engine's fleet-facing
    /// state are the bus's, not the session's, and persist.
    pub fn reset_session<P: Providers>(&mut self, bus: &mut BusController<P>) {
        self.ended = false;
        self.active = None;
        self.mode = BusMode::Osc;
        bus.cancel();
    }

    /// Serves the whole requests at the front of `bytes`. Returns how many
    /// bytes it took and the bytes of the frame store the bus still sends
    /// from, which the pipe must not write over: the pair the closure of
    /// [`Pipe::receive`] returns. `bytes` are where the pipe's bytes not yet taken
    /// are in the bus's frame store, in the order received, and they are
    /// parsed where they are. A request drives the engine and answers into
    /// `sink`, and it is taken only while `sink` has a slot for its answer
    /// (adapter-protocol sec 3). The server stops short at a request the
    /// sink has no slot for, or at the start of a request whose rest has not
    /// arrived. The caller offers the bytes left again, with the rest of the
    /// request behind them. After a framing breach or an accepted
    /// ADAPTER_IAP every byte is taken and ignored.
    ///
    /// A bus request's frame is sent from the request's own bytes, with its
    /// CRC in the two bytes behind the request when nothing follows it in
    /// `bytes`.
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
    /// The instrument requests answer UNSUPPORTED, and INFO does not report
    /// the INSTRUMENT feature: `on_pipe_instrumented` serves them.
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
    /// implement [`InstrumentProviders`]: it serves the instrument requests
    /// (adapter-protocol sec 9) as well, and INFO reports the INSTRUMENT
    /// feature.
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

    /// Drain engine events into records while `sink` has room. Call freely
    /// (idle loop, after ISR wakes, after `on_pipe`).
    pub fn pump<P: Providers>(&mut self, bus: &mut BusController<P>, sink: &mut impl RecordSink) {
        let mut idle = false;
        while !idle && sink.record(|out| self.pump_one(bus, out, &mut idle)) {}
    }

    /// Builds the record of the next engine event in `out` and returns its
    /// length. Sets `idle` when no event waits. An event no request owns
    /// builds nothing (adapter-protocol sec 3), and neither does a reply
    /// whose payload the receive ring overran before the copy: the exchange
    /// result counts it in `laps` and not in `frames`.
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

    /// Counts a reply of the active request, `copied` false for one whose
    /// FRAME is not sent, and returns the slot a sent FRAME carries.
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
    /// the bytes it took, 0 while the request is not whole, and the length
    /// of the record built in `out`, 0 for none.
    fn take<P: Providers, E: Entry<P>>(
        &mut self,
        bytes: Range<usize>,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> (usize, usize) {
        let avail = bytes.len();
        let features = self.features | E::INSTRUMENT;
        // The request is parsed where it is and named by place: the borrow
        // of the store ends before the bus is used.
        let (kind, seq, len, admitted) = {
            // The pipe offers no byte of the held frame; one it did would
            // wait here until the wire is released.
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
        let record = self.request::<P, E>(kind, seq, class, order, followed, bus, out);
        (len, record)
    }

    /// Answers a framing breach and ignores the stream until the next
    /// session.
    fn breach(&mut self, out: &mut [u8]) -> usize {
        self.ended = true;
        built(response::framing(out))
    }
}

/// Moves a payload down 2 bytes inside its own request, so the frame's CRC
/// lands on the request's last two bytes and not on the request behind it.
fn make_room<P: Providers>(
    req: StagedCommand,
    bus: &mut BusController<P>,
) -> Result<StagedCommand, SubmitError> {
    let down = |p: Span, bus: &mut BusController<P>| {
        bus.store(p.at - 2..p.end())?.copy_within(2.., 0);
        Ok(Span {
            at: p.at - 2,
            len: p.len,
        })
    };
    Ok(match req {
        StagedCommand::Exchange { id, inst, payload } => StagedCommand::Exchange {
            id,
            inst,
            payload: down(payload, bus)?,
        },
        StagedCommand::ExchangeStream {
            id,
            inst,
            payload,
            window_us,
        } => StagedCommand::ExchangeStream {
            id,
            inst,
            payload: down(payload, bus)?,
            window_us,
        },
        StagedCommand::TbExchange {
            cmd,
            addr,
            flags,
            data,
            expect,
        } => StagedCommand::TbExchange {
            cmd,
            addr,
            flags,
            data: down(data, bus)?,
            expect,
        },
        other => other,
    })
}

impl ProtocolServer {
    /// One admitted request whose body parsed: `followed` tells whether
    /// more bytes follow the request. Returns the length of the answer
    /// built in `out`, 0 when the answer comes later.
    #[allow(clippy::too_many_arguments)]
    fn request<P: Providers, E: Entry<P>>(
        &mut self,
        kind: u8,
        seq: u16,
        class: Class,
        order: Order,
        followed: bool,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> usize {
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
                    make_room(req, bus)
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

    /// Returns the length of the ERROR built in `out`, 0 when the engine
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

    /// Serves an instrument request; see [`wire::handle`].
    fn wire(op: wire::Op, kind: u8, seq: u16, bus: &mut BusController<P>, out: &mut [u8]) -> usize;
}

/// [`ProtocolServer::on_pipe`]: no instrument requests.
struct Plain;

impl<P: Providers> Entry<P> for Plain {
    const INSTRUMENT: u16 = 0;

    // Without the INSTRUMENT bit `kind::admit` refuses every instrument kind
    // before an order is made, so no op reaches here.
    fn wire(_: wire::Op, kind: u8, seq: u16, _: &mut BusController<P>, out: &mut [u8]) -> usize {
        error(out, seq, kind, ErrorCode::Unsupported)
    }
}

/// [`ProtocolServer::on_pipe_instrumented`].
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
