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
#[cfg_attr(not(feature = "instrument"), path = "wire_stub.rs")]
mod wire;

use engine::Order;

pub use crate::records::{MAX_REQUEST, MAX_RESPONSE, RecordSink};
/// Per-polarity entry cap on one edge drain: the result stays inside the
/// largest response.
pub const DRAIN_MAX: usize = 64;
// A tinyboot FRAME at the largest data fits a response.
const _: () = assert!(HEADER + 1 + 6 + MAX_TB_PAYLOAD <= MAX_RESPONSE);
/// Largest WIRE_BURST frame train: a whole request less its header.
pub const WIRE_BURST_STREAM_MAX: usize = MAX_REQUEST - HEADER;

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

#[cfg(test)]
mod tests {
    use std::vec;
    use std::vec::Vec;

    use osc_protocol::wire::{Id, Inst, Opcode, ResultCode};
    use osc_servo_abi::baud::BaudRate;

    use super::*;
    use crate::testutil::server::Rig;
    use crate::testutil::server::{BOARD_RAILS, Resp, Sink, on_pipe, ping, req, rig, stream_arm};
    use osc_adapter_protocol::code::Outcome;
    use osc_adapter_protocol::envelope::KIND_NONE;
    use osc_adapter_protocol::kind::*;
    use osc_adapter_protocol::result::{Exchange, RESET_WATCHDOG};
    use osc_bus_controller::testutil::{
        FakeBaud, FakeDeadline, FakeRing, FakeStore, FakeWire, WireOp, sealed_status,
    };
    use tinyboot_protocol::crc::{CRC_INIT, crc16};

    /// The adapter's chip features as the rig's server holds them.
    const CHIP: u16 = Features::RAILS | Features::ADAPTER_IAP;
    const MODE_OSC: u8 = BusMode::Osc.as_byte();
    const MODE_TINYBOOT: u8 = BusMode::Tinyboot.as_byte();
    /// TB_EXCHANGE `expect` (adapter-protocol sec 8).
    const EXPECT_NONE: u8 = 0;
    const EXPECT_ONE: u8 = 1;
    const EXPECT_COLLECT: u8 = 2;

    fn claims(r: &Rig) -> usize {
        r.wire
            .log()
            .iter()
            .filter(|op| **op == WireOp::Claim)
            .count()
    }

    /// The adapter's IN queue as a sink: room only while a whole response
    /// fits, and a record that does not fit is refused.
    struct Bounded {
        free: usize,
        refused: usize,
        records: Vec<Vec<u8>>,
    }

    impl RecordSink for Bounded {
        fn record(&mut self, build: impl FnOnce(&mut [u8]) -> usize) -> bool {
            if self.free < MAX_RESPONSE {
                return false;
            }
            let mut room = [0; MAX_RESPONSE];
            let len = build(&mut room);
            if len > self.free {
                self.refused += 1;
            } else if len > 0 {
                self.free -= len;
                self.records.push(room[..len].to_vec());
            }
            true
        }
    }

    #[test]
    fn a_packet_of_requests_loses_no_response() {
        let mut r = rig();
        // One 510-byte OUT packet of 102 GET_INFO requests.
        let packet: Vec<u8> = (0..102).flat_map(|seq| req(GET_INFO, seq, &[])).collect();
        assert!(packet.len() <= MAX_REQUEST);
        // The image's IN queue, empty: 4096 bytes.
        let mut sink = Bounded {
            free: 4096,
            refused: 0,
            records: Vec::new(),
        };
        r.store.write(0, &packet);
        let (mut taken, _) = on_pipe(&mut r.server, 0..packet.len(), &mut r.bus, &mut sink);
        assert!(taken < packet.len(), "the queue fills first");
        while taken < packet.len() {
            // The host reads the queue empty, the packet is offered again.
            sink.free = 4096;
            taken += on_pipe(&mut r.server, taken..packet.len(), &mut r.bus, &mut sink).0;
        }
        assert_eq!(
            sink.refused, 0,
            "every request draws one DONE (adapter-protocol sec 3)"
        );
        let seqs: Vec<u16> = sink
            .records
            .iter()
            .map(|rec| match Resp::parse(rec) {
                Resp::Done {
                    seq,
                    kind: GET_INFO,
                    ..
                } => seq,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(seqs, (0..102).collect::<Vec<u16>>(), "in order");
    }

    #[test]
    fn a_full_sink_holds_the_engine_events_back() {
        let mut r = rig();
        r.send(&ping(7, 5));
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
        let mut full = Bounded {
            free: MAX_RESPONSE - 1,
            refused: 0,
            records: Vec::new(),
        };
        r.server.pump(&mut r.bus, &mut full);
        assert!(full.records.is_empty(), "no slot, no poll");
        r.pump();
        let got = r.take();
        assert!(
            matches!(
                got[..],
                [Resp::Frame { seq: 7, .. }, Resp::Done { seq: 7, .. }]
            ),
            "{got:?}"
        );
    }

    #[test]
    fn get_info_reports_features_limits_and_bus_state() {
        let mut r = rig();
        r.send(&req(GET_INFO, 3, &[]));
        let [
            Resp::Done {
                seq: 3,
                kind,
                result,
            },
        ] = &r.take()[..]
        else {
            panic!("one DONE");
        };
        assert_eq!(*kind, GET_INFO);
        assert_eq!(result.len(), Info::LEN);
        let info = Info::parse(result).expect("INFO result");
        let instrument = if cfg!(feature = "instrument") {
            Features::INSTRUMENT
        } else {
            0
        };
        let mut want = Info::default();
        want.features = Features(CHIP | instrument);
        want.ticks_per_us = 1;
        want.max_request = MAX_REQUEST as u16;
        want.max_response = MAX_RESPONSE as u16;
        want.mode = BusMode::Osc;
        want.bps = 1_000_000;
        want.deadline_us = 1000;
        assert_eq!(info, want);
        assert_eq!(info.version, 1, "adapter-protocol sec 4");
    }

    #[test]
    fn features_the_server_cannot_serve_are_not_reported() {
        let mut r = rig();
        r.server = ProtocolServer::new(0xFFFF, BOARD_RAILS);
        r.send(&req(GET_INFO, 0, &[]));
        let [Resp::Done { result, .. }] = &r.take()[..] else {
            panic!("one DONE");
        };
        let features = Info::parse(result).unwrap().features.0;
        assert_eq!(
            features & !Features::INSTRUMENT,
            CHIP | Features::TINYBOOT,
            "no bit 4+"
        );
    }

    #[test]
    fn info_carries_diag_and_live_uptime() {
        let mut r = rig();
        let mut diag = Diag::default();
        diag.reset = RESET_WATCHDOG;
        diag.phase = 5;
        diag.crash_seq = 3;
        diag.cause = 5;
        diag.pc = 0x2a1c;
        diag.addr = 0x2000_4000;
        diag.crystal_fail = 1;
        diag.resets = 4;
        r.server.set_diag(diag);
        r.server.set_uptime_ticks(5_000_000_123);
        r.send(&req(GET_INFO, 0, &[]));
        let [Resp::Done { result, .. }] = &r.take()[..] else {
            panic!("one DONE");
        };
        let info = Info::parse(result).unwrap();
        diag.uptime_ms = 5_000_000;
        assert_eq!(info.diag, diag, "1 tick/us");
    }

    #[test]
    fn info_reports_the_bus_rate_and_deadline_it_inherits() {
        let mut r = rig();
        r.send(&req(SET_BUS, 1, &[MODE_OSC, 0x80, 0x84, 0x1E, 0]));
        r.pump();
        r.send(&req(OSC_DEADLINE, 2, &500u16.to_le_bytes()));
        r.pump();
        r.reset_session();
        r.take();
        r.send(&req(GET_INFO, 0, &[]));
        let [Resp::Done { result, .. }] = &r.take()[..] else {
            panic!("one DONE");
        };
        let info = Info::parse(result).unwrap();
        assert_eq!((info.bps, info.deadline_us), (2_000_000, 500));
    }

    #[test]
    fn exchange_streams_frames_then_done_on_its_seq() {
        let mut r = rig();
        r.send(&ping(0x1234, 5));
        assert!(r.take().is_empty(), "no reply yet");
        assert_eq!(r.wire.log()[0], WireOp::Claim, "engine took the wire");

        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[7, 0, 1]));
        r.pump();
        let got = r.take();
        let inst = Inst::status(ResultCode::Ok, false).as_byte();
        assert_eq!(
            got[0],
            Resp::Frame {
                seq: 0x1234,
                slot: 0,
                bytes: vec![5, inst, 7, 0, 1]
            }
        );
        let Resp::Done { seq, kind, result } = &got[1] else {
            panic!("DONE");
        };
        assert_eq!((*seq, *kind), (0x1234, OSC_EXCHANGE));
        let x = Exchange::parse(result).expect("exchange result");
        assert_eq!(x.outcome, Outcome::Complete);
        assert_eq!(x.frames, 1);

        // Retired: the next exchange is accepted.
        r.send(&ping(0x1235, 5));
        assert!(r.take().is_empty(), "accepted, no ERROR");
    }

    /// The ring laps between the engine's walk and the server's copy of the
    /// payload: no FRAME is queued, and the exchange result counts the lap
    /// and no frame.
    #[test]
    fn a_reply_the_ring_overran_before_its_copy_queues_no_frame() {
        let mut r = rig();
        r.send(&ping(0x1234, 5));
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[7, 0, 1]));
        // The walk reads the count once, the copy's read sees the lap.
        r.ring.lap_after_reads(1);
        r.pump();
        let got = r.take();
        let [Resp::Done { seq, kind, result }] = &got[..] else {
            panic!("only the DONE, got {got:?}");
        };
        assert_eq!((*seq, *kind), (0x1234, OSC_EXCHANGE));
        let x = Exchange::parse(result).expect("exchange result");
        assert_eq!((x.outcome, x.frames, x.laps), (Outcome::Complete, 0, 1));
    }

    /// The slots of the FRAMEs in `got`, and the exchange result its DONE
    /// ends with.
    fn slots_and_result(got: &[Resp]) -> (Vec<u8>, Exchange) {
        let slots = got
            .iter()
            .filter_map(|x| match x {
                Resp::Frame { slot, .. } => Some(*slot),
                _ => None,
            })
            .collect();
        let Some(Resp::Done { result, .. }) = got.last() else {
            panic!("ends with a DONE: {got:?}");
        };
        (slots, Exchange::parse(result).expect("exchange result"))
    }

    /// A burst frame the ring overran before its copy: the FRAMEs sent are
    /// numbered with no gap, and `frames` counts them (adapter-protocol
    /// sec 7.2).
    #[test]
    fn a_stream_frame_lost_at_its_copy_leaves_no_slot_gap() {
        let mut r = rig();
        r.send(&stream_arm(9, 100_000));
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
        r.pump();
        r.ring
            .frame(&sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]));
        r.ring.lap_after_reads(1);
        r.pump();
        r.ring
            .frame(&sealed_status(5, ResultCode::Stream, &[1, 1, 1, 0, 9, 9]));
        r.pump();
        let (slots, x) = slots_and_result(&r.take());
        assert_eq!(slots, [0, 1]);
        assert_eq!((x.outcome, x.frames), (Outcome::Complete, 2));
        assert_ne!(x.laps, 0, "the loss shows in laps");
    }

    /// A burst that ends at its window after a frame lost at its copy: the
    /// missing slot follows the FRAMEs sent.
    #[test]
    fn a_stream_timeout_after_a_lost_frame_names_the_next_slot() {
        let mut r = rig();
        r.send(&stream_arm(9, 100_000));
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
        r.pump();
        r.ring
            .frame(&sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]));
        r.ring.lap_after_reads(1);
        r.pump();
        r.clock.advance(100_000);
        r.pump();
        let (slots, x) = slots_and_result(&r.take());
        assert_eq!(slots, [0]);
        assert_eq!((x.outcome, x.frames), (Outcome::Timeout { slot: 1 }, 1));
    }

    /// A chain reply the ring overran before its copy: the other replies
    /// keep their list positions.
    #[test]
    fn a_chain_reply_lost_at_its_copy_keeps_the_list_positions() {
        let mut r = rig();
        let ids = [Id::new(5), Id::new(6), Id::new(7)];
        let mut p = [0u8; 16];
        let n = osc_protocol::build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
        let mut body = vec![
            Id::BROADCAST.as_byte(),
            Inst::instruction(Opcode::Gread, 0).as_byte(),
        ];
        body.extend_from_slice(&p[..n]);
        r.send(&req(OSC_EXCHANGE, 3, &body));
        r.bus.on_tx_complete();
        for (k, id) in ids.iter().enumerate() {
            r.ring
                .frame(&sealed_status(id.as_byte(), ResultCode::Ok, &[0; 4]));
            if k == 1 {
                r.ring.lap_after_reads(1);
            }
            r.pump();
        }
        let (slots, x) = slots_and_result(&r.take());
        assert_eq!(slots, [0, 2]);
        assert_eq!((x.outcome, x.frames), (Outcome::Complete, 2));
        assert_ne!(x.laps, 0, "the loss shows in laps");
    }

    #[test]
    fn stream_exchange_collects_the_burst_on_its_seq() {
        let mut r = rig();
        r.send(&stream_arm(9, 100_000));
        assert_eq!(r.wire.log()[0], WireOp::Claim, "engine took the wire");

        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
        r.ring
            .frame(&sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]));
        r.ring
            .frame(&sealed_status(5, ResultCode::Stream, &[1, 1, 1, 0, 9, 9]));
        r.pump();

        // Ack + two burst frames on seq 9, then the DONE.
        let got = r.take();
        assert_eq!(got.len(), 4);
        for (i, f) in got[..3].iter().enumerate() {
            let Resp::Frame { seq, slot, .. } = f else {
                panic!("FRAME");
            };
            assert_eq!((*seq, *slot as usize), (9, i), "slot = arrival index");
        }
        let Resp::Done { kind, result, .. } = &got[3] else {
            panic!("DONE");
        };
        assert_eq!(*kind, OSC_STREAM);
        assert_eq!(Exchange::parse(result).unwrap().frames, 3);
    }

    #[test]
    fn timeout_names_the_missing_slot() {
        let mut r = rig();
        r.send(&ping(4, 5));
        r.bus.on_tx_complete();
        r.clock.advance(100_000);
        r.pump();
        let [Resp::Done { result, .. }] = &r.take()[..] else {
            panic!("one DONE");
        };
        assert_eq!(
            Exchange::parse(result).unwrap().outcome,
            Outcome::Timeout { slot: 0 }
        );
    }

    #[test]
    fn exchange_body_checks() {
        let inst = Inst::instruction(Opcode::Ping, 0).as_byte();
        let cases: [(&[u8], ErrorCode); 3] = [
            // Short of the fixed fields.
            (&[5], ErrorCode::Malformed),
            (&[0, inst], ErrorCode::BadId),
            (
                &[5, Inst::status(ResultCode::Ok, false).as_byte()],
                ErrorCode::BadInst,
            ),
        ];
        for (body, code) in cases {
            let mut r = rig();
            r.send(&req(OSC_EXCHANGE, 6, body));
            assert_eq!(
                r.take(),
                [Resp::Error {
                    seq: 6,
                    kind: OSC_EXCHANGE,
                    code
                }],
                "{body:?}"
            );
            assert!(r.wire.log().is_empty(), "nothing reached the wire");
        }
    }

    #[test]
    fn exchange_payload_errors_map_from_the_engine() {
        let mut r = rig();
        // A READ needs addr + count.
        let inst = Inst::instruction(Opcode::Read, 0).as_byte();
        r.send(&req(OSC_EXCHANGE, 1, &[5, inst, 1]));
        let mut body = vec![5, Inst::instruction(Opcode::Write, 0).as_byte()];
        body.extend_from_slice(&[0; 300]);
        r.send(&req(OSC_EXCHANGE, 2, &body));
        let codes: Vec<ErrorCode> = r
            .take()
            .iter()
            .map(|x| match x {
                Resp::Error { code, .. } => *code,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(codes, [ErrorCode::BadPayload, ErrorCode::TooLong]);
    }

    #[test]
    fn a_span_with_no_room_for_its_frame_answers_too_long() {
        let mut r = rig();
        let req = StagedCommand::Exchange {
            id: Id::new(5),
            inst: Inst::instruction(Opcode::Ping, 0),
            payload: osc_bus_controller::engine::Span {
                at: REQUEST_BUFFER_LEN - 1,
                len: 0,
            },
        };
        let mut out = [0; MAX_RESPONSE];
        let n = r.server.submit(7, OSC_EXCHANGE, req, &mut r.bus, &mut out);
        assert_eq!(
            Resp::parse(&out[..n]),
            Resp::Error {
                seq: 7,
                kind: OSC_EXCHANGE,
                code: ErrorCode::TooLong
            }
        );
        assert!(r.wire.log().is_empty(), "nothing reached the wire");
    }

    #[test]
    fn stream_window_past_the_tick_horizon_is_malformed() {
        let max = u32::MAX / 2 / <FakeDeadline>::TICKS_PER_US;
        let mut r = rig();
        r.send(&stream_arm(1, max + 1));
        r.send(&stream_arm(2, max));
        // Busy now: MALFORMED still wins.
        r.send(&stream_arm(3, max + 1));
        r.send(&stream_arm(4, max));
        let err = |seq, code| Resp::Error {
            seq,
            kind: OSC_STREAM,
            code,
        };
        assert_eq!(
            r.take(),
            [
                err(1, ErrorCode::Malformed),
                err(3, ErrorCode::Malformed),
                err(4, ErrorCode::Busy)
            ]
        );
        assert_eq!(claims(&r), 1, "only the fitting window reached the wire");
    }

    #[test]
    fn bus_requests_answer_busy_while_one_is_outstanding() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.send(&ping(2, 5));
        r.send(&req(OSC_RESCUE, 3, &[]));
        r.send(&req(OSC_DEADLINE, 4, &[0, 1]));
        r.send(&req(SET_BUS, 5, &[MODE_OSC, 0x20, 0xA1, 0x07, 0]));
        r.send(&req(ADAPTER_IAP, 6, &[]));
        let got = r.take();
        let want: Vec<Resp> = [
            (2, OSC_EXCHANGE),
            (3, OSC_RESCUE),
            (4, OSC_DEADLINE),
            (5, SET_BUS),
            (6, ADAPTER_IAP),
        ]
        .into_iter()
        .map(|(seq, kind)| Resp::Error {
            seq,
            kind,
            code: ErrorCode::Busy,
        })
        .collect();
        assert_eq!(got, want);
        assert_eq!(r.server.take_adapter_request(), None, "IAP not queued");
    }

    #[test]
    fn immediate_requests_answer_while_the_bus_is_busy() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.send(&req(GET_INFO, 2, &[]));
        r.send(&req(RAILS, 3, &[0, 0]));
        let got = r.take();
        assert!(
            matches!(
                &got[..],
                [
                    Resp::Done {
                        seq: 2,
                        kind: GET_INFO,
                        ..
                    },
                    Resp::Done {
                        seq: 3,
                        kind: RAILS,
                        ..
                    }
                ]
            ),
            "{got:?}"
        );
        // The exchange still closes on its own seq.
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[7, 0, 1]));
        r.pump();
        let got = r.take();
        assert!(matches!(
            got.last(),
            Some(Resp::Done {
                seq: 1,
                kind: OSC_EXCHANGE,
                ..
            })
        ));
    }

    #[test]
    fn unknown_and_unsupported_kinds() {
        let mut r = rig();
        r.server = ProtocolServer::new(0, BOARD_RAILS);
        for kind in [0x03, 0x11, 0x24, 0x31, 0x68, 0x7F, 0x80, 0xFF] {
            r.send(&req(kind, 1, &[]));
            assert_eq!(
                r.take(),
                [Resp::Error {
                    seq: 1,
                    kind,
                    code: ErrorCode::UnknownKind
                }],
                "kind {kind:#04x}"
            );
        }
        let mut unsupported = vec![RAILS, ADAPTER_IAP, TB_EXCHANGE];
        if !cfg!(feature = "instrument") {
            unsupported.extend(WIRE_SEND..=ADAPTER_PANIC);
        }
        for kind in unsupported {
            // Precedence: UNSUPPORTED before the body is looked at.
            r.send(&req(kind, 2, &[0xEE; 9]));
            assert_eq!(
                r.take(),
                [Resp::Error {
                    seq: 2,
                    kind,
                    code: ErrorCode::Unsupported
                }],
                "kind {kind:#04x}"
            );
        }
        assert!(r.wire.log().is_empty());
    }

    /// Engine providers with no instrument side, as a port that serves none
    /// implements them.
    struct PlainProviders;

    impl osc_bus_controller::traits::Providers for PlainProviders {
        type Ring = FakeRing;
        type Deadline = FakeDeadline;
        type Tx = FakeWire;
        type Baud = FakeBaud;
        type Store = FakeStore;
    }

    /// `on_pipe` serves a port without the instrument providers, in a build
    /// with or without the `instrument` feature, as the basic profile.
    #[test]
    fn the_plain_entry_serves_no_instrument_request() {
        let (store, ring) = (FakeStore::new(), FakeRing::new());
        let wire = FakeWire::new(&store, &ring);
        let mut bus = BusController::<PlainProviders>::new(
            ring,
            FakeDeadline::new(),
            wire,
            FakeBaud::default(),
            store.clone(),
            BaudRate::B1000000,
        );
        let mut server = ProtocolServer::new(CHIP, BOARD_RAILS);
        let mut sink = Sink::default();
        let mut bytes = req(GET_INFO, 1, &[]);
        for kind in WIRE_SEND..=ADAPTER_PANIC {
            bytes.extend(req(kind, 2, &[]));
        }
        store.write(0, &bytes);
        let (taken, _) = server.on_pipe(0..bytes.len(), &mut bus, &mut sink);
        assert_eq!(taken, bytes.len());
        let got: Vec<Resp> = sink.records.iter().map(|r| Resp::parse(r)).collect();
        let Resp::Done { result, .. } = &got[0] else {
            panic!("INFO first: {got:?}");
        };
        assert_eq!(
            Info::parse(result).unwrap().features.0,
            CHIP,
            "no INSTRUMENT"
        );
        let want: Vec<Resp> = (WIRE_SEND..=ADAPTER_PANIC)
            .map(|kind| Resp::Error {
                seq: 2,
                kind,
                code: ErrorCode::Unsupported,
            })
            .collect();
        assert_eq!(got[1..], want);
    }

    #[cfg(not(feature = "instrument"))]
    #[test]
    fn adapter_panic_is_unsupported_without_instrument() {
        let mut r = rig();
        r.send(&req(ADAPTER_PANIC, 3, &[]));
        assert_eq!(
            r.take(),
            [Resp::Error {
                seq: 3,
                kind: ADAPTER_PANIC,
                code: ErrorCode::Unsupported
            }]
        );
        r.send(&req(GET_INFO, 4, &[]));
        assert!(matches!(r.take()[..], [Resp::Done { seq: 4, .. }]));
    }

    /// Adapter-protocol sec 3.4: a bus mode the adapter does not have is a
    /// body check, ahead of BUSY, and a rate is a content check, behind it.
    #[test]
    fn set_bus_answers_unsupported_ahead_of_busy_and_bad_rate_behind_it() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.send(&req(SET_BUS, 2, &[2, 0x40, 0x42, 0x0F, 0]));
        r.send(&req(SET_BUS, 3, &[MODE_OSC, 0x2F, 0x27, 0x0F, 0]));
        assert_eq!(
            r.take(),
            [
                Resp::Error {
                    seq: 2,
                    kind: SET_BUS,
                    code: ErrorCode::Unsupported
                },
                Resp::Error {
                    seq: 3,
                    kind: SET_BUS,
                    code: ErrorCode::Busy
                },
            ]
        );
    }

    #[test]
    fn unknown_kind_wins_over_busy() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.send(&req(0x40, 2, &[]));
        r.send(&req(OSC_RESCUE, 3, &[1]));
        assert_eq!(
            r.take(),
            [
                Resp::Error {
                    seq: 2,
                    kind: 0x40,
                    code: ErrorCode::UnknownKind
                },
                Resp::Error {
                    seq: 3,
                    kind: OSC_RESCUE,
                    code: ErrorCode::Malformed
                },
            ],
            "MALFORMED ahead of BUSY"
        );
    }

    #[test]
    fn malformed_bodies() {
        let cases: [(u8, &[u8]); 10] = [
            (GET_INFO, &[0]),
            (RAILS, &[1]),
            (RAILS, &[1, 1, 1]),
            (RAILS, &[0b100, 0b11]),
            (ADAPTER_IAP, &[0]),
            (SET_BUS, &[MODE_OSC, 0x20, 0xA1, 0x07]),
            (OSC_RESCUE, &[0]),
            (OSC_DEADLINE, &[1, 2, 3]),
            (OSC_STREAM, &[1, 0, 0, 0, 5]),
            (OSC_STREAM, &[0, 0, 0, 0, 5, 0x10]),
        ];
        for (kind, body) in cases {
            let mut r = rig();
            r.send(&req(kind, 7, body));
            assert_eq!(
                r.take(),
                [Resp::Error {
                    seq: 7,
                    kind,
                    code: ErrorCode::Malformed
                }],
                "kind {kind:#04x} body {body:?}"
            );
            assert_eq!(r.server.take_adapter_request(), None);
        }
    }

    #[test]
    fn set_bus_moves_the_rate_and_echoes_it() {
        let mut r = rig();
        let mut body = vec![MODE_OSC];
        body.extend_from_slice(&3_000_000u32.to_le_bytes());
        r.send(&req(SET_BUS, 8, &body));
        r.pump();
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 8,
                kind: SET_BUS,
                result: body
            }]
        );
        assert_eq!(r.baud.applied(), vec![BaudRate::B3000000]);
    }

    #[test]
    fn set_bus_refuses_other_rates_and_the_tinyboot_mode() {
        let mut r = rig();
        r.send(&req(SET_BUS, 1, &[MODE_OSC, 0x2F, 0x27, 0x0F, 0]));
        r.send(&req(SET_BUS, 2, &[MODE_TINYBOOT, 0x00, 0xC2, 0x01, 0]));
        assert_eq!(
            r.take(),
            [
                Resp::Error {
                    seq: 1,
                    kind: SET_BUS,
                    code: ErrorCode::BadRate
                },
                Resp::Error {
                    seq: 2,
                    kind: SET_BUS,
                    code: ErrorCode::Unsupported
                },
            ]
        );
        assert!(r.baud.applied().is_empty());
    }

    #[test]
    fn rescue_and_deadline_close_with_their_results() {
        let mut r = rig();
        r.send(&req(OSC_DEADLINE, 0x0A, &200u16.to_le_bytes()));
        r.pump();
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 0x0A,
                kind: OSC_DEADLINE,
                result: vec![]
            }]
        );
        assert_eq!(r.bus.response_deadline_us(), 200);
        assert_eq!(
            r.bus.flash_stall_us(),
            osc_bus_controller::engine::DEFAULT_FLASH_STALL_US,
            "the protocol states no stall: the OSC servo's"
        );

        r.send(&req(OSC_RESCUE, 0x0B, &[]));
        assert_eq!(r.wire.log()[..2], [WireOp::Claim, WireOp::HoldLow]);
        r.clock.advance(1_000);
        r.pump();
        let [Resp::Done { seq, kind, result }] = &r.take()[..] else {
            panic!("one DONE");
        };
        assert_eq!((*seq, *kind), (0x0B, OSC_RESCUE));
        let x = Exchange::parse(result).unwrap();
        assert_eq!((x.outcome, x.tick), (Outcome::Sent, 1_000));
        assert_eq!(r.bus.bps(), 500_000, "rescued to 0.5M");
    }

    #[test]
    fn rails_set_and_queue_the_absolute_state() {
        let mut r = rig();
        r.send(&req(RAILS, 1, &[0b01, 0b11]));
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 1,
                kind: RAILS,
                result: vec![0b01]
            }]
        );
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::SetRails {
                v3v3: true,
                v5: false
            })
        );

        // The mirror holds the absolute state: back-to-back sets give the
        // last one.
        r.send(&req(RAILS, 2, &[0b10, 0b11]));
        r.send(&req(RAILS, 3, &[0b11, 0b11]));
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::SetRails {
                v3v3: true,
                v5: true
            })
        );
    }

    #[test]
    fn masked_rails_compose_against_the_mirror() {
        let mut r = rig();
        // 5V off, 3V3 untouched: the boot mirror is both on.
        r.send(&req(RAILS, 1, &[0b00, 0b10]));
        r.send(&req(RAILS, 2, &[0b00, 0b01]));
        let states: Vec<Vec<u8>> = r
            .take()
            .into_iter()
            .map(|x| match x {
                Resp::Done { result, .. } => result,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(states, [vec![0b01], vec![0b00]]);
    }

    #[test]
    fn the_rails_follow_the_board() {
        let mut r = rig();
        let rails = Rails {
            present: 0b01,
            boot: 0b00,
        };
        r.server = ProtocolServer::new(Features::RAILS, rails);
        r.send(&req(RAILS, 1, &[0b00, 0b00]));
        r.send(&req(RAILS, 2, &[0b10, 0b10]));
        r.send(&req(RAILS, 3, &[0b11, 0b11]));
        let states: Vec<Vec<u8>> = r
            .take()
            .into_iter()
            .map(|resp| match resp {
                Resp::Done { result, .. } => result,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(states, [vec![0b00], vec![0b00], vec![0b01]], "no 5V rail");
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::SetRails {
                v3v3: true,
                v5: false
            })
        );
    }

    #[test]
    fn zero_mask_reads_the_rails_without_driving_them() {
        let mut r = rig();
        r.send(&req(RAILS, 1, &[0b11, 0b00]));
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 1,
                kind: RAILS,
                result: vec![BOARD_RAILS.boot]
            }]
        );
        assert_eq!(r.server.take_adapter_request(), None);
    }

    #[test]
    fn adapter_iap_answers_and_queues_the_request() {
        let mut r = rig();
        r.send(&req(ADAPTER_IAP, 0x55, &[]));
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 0x55,
                kind: ADAPTER_IAP,
                result: vec![]
            }]
        );
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::EnterLoader)
        );
        assert_eq!(r.server.take_adapter_request(), None, "drained");
        assert!(r.wire.log().is_empty(), "nothing reaches the bus");
    }

    #[test]
    fn nothing_behind_an_accepted_adapter_iap_is_served() {
        let mut r = rig();
        let mut bytes = req(ADAPTER_IAP, 1, &[]);
        bytes.extend(req(RAILS, 2, &[0b00, 0b01]));
        bytes.extend(ping(3, 5));
        bytes.extend(req(GET_INFO, 4, &[]));
        r.send(&bytes);
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 1,
                kind: ADAPTER_IAP,
                result: vec![]
            }],
            "the DONE of ADAPTER_IAP is the last record (adapter-protocol sec 5.3)"
        );
        assert!(r.wire.log().is_empty(), "nothing reached the wire");
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::EnterLoader)
        );
        assert_eq!(r.server.take_adapter_request(), None, "no rails behind it");

        r.send(&req(GET_INFO, 5, &[]));
        assert!(r.take().is_empty(), "later deliveries are ignored too");
        r.reset_session();
        r.send(&req(GET_INFO, 6, &[]));
        assert!(matches!(r.take()[..], [Resp::Done { seq: 6, .. }]));
    }

    #[test]
    fn rails_then_adapter_iap_in_one_delivery_gives_both_rails_first() {
        let mut r = rig();
        let mut bytes = req(RAILS, 1, &[0b01, 0b11]);
        bytes.extend(req(ADAPTER_IAP, 2, &[]));
        r.send(&bytes);
        let got = r.take();
        assert_eq!(got.len(), 2, "both answered DONE: {got:?}");
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::SetRails {
                v3v3: true,
                v5: false
            })
        );
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::EnterLoader)
        );
        assert_eq!(r.server.take_adapter_request(), None, "drained");
    }

    #[test]
    fn records_reassemble_across_deliveries() {
        let mut r = rig();
        let bytes = ping(7, 5);
        for chunk in bytes.chunks(1) {
            assert_eq!(claims(&r), 0, "partial request: not submitted");
            r.send(chunk);
        }
        assert_eq!(claims(&r), 1);

        // Two requests in one delivery both land.
        let mut r = rig();
        let mut two = req(GET_INFO, 1, &[]);
        two.extend_from_slice(&req(RAILS, 2, &[0, 0]));
        r.send(&two);
        assert_eq!(done_seqs(&mut r), [1, 2]);

        // A delivery that ends inside the next request keeps that head.
        let mut r = rig();
        let mut joined = req(GET_INFO, 1, &[]);
        let next = req(RAILS, 2, &[0, 0]);
        joined.extend_from_slice(&next[..3]);
        r.send(&joined);
        r.send(&next[3..]);
        assert_eq!(done_seqs(&mut r), [1, 2]);
    }

    /// The frame a NOREPLY WRITE of `data` to servo 5 puts on the bus
    /// behind the break, and the request that asks for it.
    fn noreply_write(seq: u16, data: &[u8]) -> (Vec<u8>, Vec<u8>) {
        let inst = Inst::instruction(Opcode::Write, Inst::FLAG_NOREPLY);
        let mut payload = [0u8; 256];
        let n = osc_protocol::build::write(&mut payload, 0x0100, data).unwrap();
        let mut body = vec![5, inst.as_byte()];
        body.extend_from_slice(&payload[..n]);
        let mut frame = osc_protocol::buf::FrameBuf::<264>::new();
        frame.start(Id::new(5), inst);
        frame.payload_mut()[..n].copy_from_slice(&payload[..n]);
        let frame = frame.finish(n).unwrap().seal()[1..].to_vec();
        (req(OSC_EXCHANGE, seq, &body), frame)
    }

    fn sent(r: &Rig) -> Vec<Vec<u8>> {
        r.wire
            .log()
            .into_iter()
            .filter_map(|op| match op {
                WireOp::Send(b) => Some(b),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn a_lone_bus_request_is_sent_where_it_is_with_its_crc_behind_it() {
        let mut r = rig();
        let (request, frame) = noreply_write(1, &[7; 250]);
        r.send(&request);
        // `ID LEN INST` over the request's last seq byte and its `id inst`,
        // the CRC in the two bytes behind the request: no payload byte moved.
        let start = HEADER - 1;
        assert_eq!(r.store.in_flight(), Some(start..request.len() + 2));
        assert_eq!(sent(&r), [frame]);
    }

    #[test]
    fn on_pipe_returns_the_bytes_the_bus_still_sends_from() {
        let mut r = rig();
        let (request, _) = noreply_write(1, &[7; 20]);
        r.store.write(0, &request);
        let (taken, held) = on_pipe(&mut r.server, 0..request.len(), &mut r.bus, &mut r.sink);
        assert_eq!(taken, request.len());
        assert_eq!(held, Some(HEADER - 1..request.len() + 2));
        assert_eq!(held, r.bus.held().map(|h| h.at..h.end()));
    }

    #[test]
    fn a_bus_request_followed_by_a_record_keeps_both() {
        for len in [1, 2, 3, 100, 250] {
            let mut r = rig();
            let data: Vec<u8> = (0..len).map(|i| i as u8 ^ 0x5A).collect();
            let (request, frame) = noreply_write(1, &data);
            let info = req(GET_INFO, 2, &[]);
            r.send(&[request.clone(), info].concat());
            // The payload moved down 2 inside its own request, so the CRC
            // ends where the request does and the GET_INFO behind it parsed
            // whole.
            assert_eq!(
                r.store.in_flight(),
                Some(HEADER - 3..request.len()),
                "len {len}"
            );
            assert_eq!(sent(&r), [frame], "len {len}");
            assert_eq!(done_seqs(&mut r), [2]);
            r.wire.complete();
            r.bus.on_tx_complete();
            r.pump();
            assert_eq!(done_seqs(&mut r), [1]);
        }
    }

    #[test]
    fn a_tinyboot_request_followed_by_a_record_keeps_both() {
        for followed in [false, true] {
            let mut r = tb_rig();
            to_tinyboot(&mut r, 115_200);
            let data = [0x11, 0x22, 0x33];
            let mut bytes = tb_req(2, EXPECT_NONE, 0, &data);
            if followed {
                bytes.extend_from_slice(&req(GET_INFO, 3, &[]));
            }
            r.send(&bytes);
            // The rate change paces the frame.
            r.clock.advance(100_000);
            r.pump();
            let frame = tb_wire(3, 0, 0x080400, 0x01, &data);
            assert_eq!(sent(&r), [frame], "followed {followed}");
            r.wire.complete();
            r.bus.on_tx_complete();
            r.pump();
            let want: &[u16] = if followed { &[3, 2] } else { &[2] };
            assert_eq!(done_seqs(&mut r), want);
        }
    }

    fn done_seqs(r: &mut Rig) -> Vec<u16> {
        r.take()
            .iter()
            .map(|x| match x {
                Resp::Done { seq, .. } => *seq,
                other => panic!("{other:?}"),
            })
            .collect()
    }

    #[test]
    fn a_request_at_the_size_limit_is_accepted() {
        let mut r = rig();
        let body = vec![0; MAX_REQUEST - HEADER];
        r.send(&req(GET_INFO, 1, &body));
        assert_eq!(
            r.take(),
            [Resp::Error {
                seq: 1,
                kind: GET_INFO,
                code: ErrorCode::Malformed
            }],
            "parsed as a request, not a breach"
        );
    }

    #[test]
    fn framing_breach_answers_once_and_goes_deaf_until_a_new_session() {
        for len in [0u16, 2, (MAX_REQUEST - 1) as u16] {
            let mut r = rig();
            // A good request ahead of the breach in the same delivery lands.
            let mut bytes = req(GET_INFO, 1, &[]);
            bytes.extend_from_slice(&len.to_le_bytes());
            bytes.extend_from_slice(&ping(2, 5));
            r.send(&bytes);
            let got = r.take();
            assert!(matches!(got[0], Resp::Done { seq: 1, .. }), "{got:?}");
            assert_eq!(
                got[1..],
                [Resp::Error {
                    seq: SEQ_NONE,
                    kind: KIND_NONE,
                    code: ErrorCode::Framing
                }],
                "len {len}"
            );
            // Deaf: neither the rest of the delivery nor later ones parse.
            r.send(&ping(3, 5));
            assert!(r.take().is_empty());
            assert!(r.wire.log().is_empty(), "nothing reached the wire");

            r.reset_session();
            r.send(&req(GET_INFO, 4, &[]));
            assert!(matches!(r.take()[..], [Resp::Done { seq: 4, .. }]));
        }
    }

    #[test]
    fn a_request_on_the_reserved_seq_breaches_the_session() {
        let mut r = rig();
        let mut bytes = req(GET_INFO, SEQ_NONE, &[]);
        bytes.extend_from_slice(&req(GET_INFO, 1, &[]));
        r.send(&bytes);
        assert_eq!(
            r.take(),
            [Resp::Error {
                seq: SEQ_NONE,
                kind: KIND_NONE,
                code: ErrorCode::Framing
            }]
        );
        r.send(&req(GET_INFO, 2, &[]));
        assert!(r.take().is_empty(), "deaf until a new session");

        r.reset_session();
        r.send(&req(GET_INFO, 3, &[]));
        assert!(matches!(r.take()[..], [Resp::Done { seq: 3, .. }]));
    }

    #[test]
    fn a_bus_event_no_request_owns_sends_nothing() {
        let mut r = rig();
        r.bus
            .submit(StagedCommand::Exchange {
                id: Id::new(5),
                inst: Inst::instruction(Opcode::Ping, 0),
                payload: Span { at: 10, len: 0 },
            })
            .unwrap();
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[7, 0, 1]));
        r.pump();
        assert!(r.take().is_empty(), "no FRAME or DONE on seq 0xFFFF");
        assert!(!r.bus.busy());

        r.send(&ping(1, 5));
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[7, 0, 1]));
        r.pump();
        assert!(
            matches!(
                r.take()[..],
                [Resp::Frame { seq: 1, .. }, Resp::Done { seq: 1, .. }]
            ),
            "a request's own events still flow"
        );
    }

    #[test]
    fn new_session_drops_the_half_received_request() {
        let mut r = rig();
        let bytes = ping(7, 5);
        r.send(&bytes[..3]);
        r.reset_session();
        r.send(&req(GET_INFO, 0, &[]));
        assert!(matches!(r.take()[..], [Resp::Done { kind: GET_INFO, .. }]));
        assert!(r.wire.log().is_empty(), "the fragment never submitted");
    }

    #[test]
    fn new_session_cancels_the_exchange_and_frees_the_bus() {
        let mut r = rig();
        r.send(&ping(0x1234, 5));
        r.bus.on_tx_complete();
        r.reset_session();
        // The old reply lands after the cancel: nobody collects it.
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[7, 0, 1]));
        r.pump();
        assert!(r.take().is_empty(), "old FRAME + DONE never recorded");

        // The bus is free at once; the new frame waits out the quiet.
        r.send(&ping(0, 5));
        assert!(r.take().is_empty(), "accepted, no ERROR");
        assert_eq!(claims(&r), 1, "paced: no frame yet");
        // Past the old reply's re-armed window.
        r.clock.advance(3_000);
        r.pump();
        assert_eq!(claims(&r), 2, "frame sent after the quiet");
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[7, 0, 1]));
        r.pump();
        let got = r.take();
        assert!(
            matches!(
                got[..],
                [
                    Resp::Frame { seq: 0, .. },
                    Resp::Done {
                        seq: 0,
                        kind: OSC_EXCHANGE,
                        ..
                    }
                ]
            ),
            "{got:?}"
        );
    }

    #[test]
    fn new_session_cuts_a_frame_still_on_the_wire() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.reset_session();
        assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
        // The cut frame's TC lands late and changes nothing.
        r.bus.on_tx_complete();
        r.pump();
        assert!(r.take().is_empty());
        assert!(!r.bus.busy());
    }

    #[test]
    fn new_session_cancels_a_burst_mid_stream() {
        let mut r = rig();
        r.send(&stream_arm(9, 100_000));
        r.bus.on_tx_complete();
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
        r.pump();
        assert_eq!(r.take().len(), 1, "the arm's ack reached the old session");

        // Bus reset then SET_CONFIGURATION: two resets, one cancel.
        r.reset_session();
        r.reset_session();
        r.ring
            .frame(&sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]));
        r.pump();
        assert!(r.take().is_empty(), "burst frames never recorded");
        r.send(&ping(0, 5));
        assert!(r.take().is_empty(), "accepted: the bus is free");
    }

    #[test]
    fn adapter_state_survives_a_new_session() {
        let mut r = rig();
        r.send(&req(RAILS, 1, &[0b01, 0b11]));
        r.server.take_adapter_request();
        r.reset_session();
        r.take();
        r.send(&req(RAILS, 0, &[0, 0]));
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 0,
                kind: RAILS,
                result: vec![0b01]
            }]
        );
    }
    fn tb_rig() -> Rig {
        let mut r = rig();
        r.server = ProtocolServer::new(CHIP | Features::TINYBOOT, BOARD_RAILS);
        r
    }

    fn set_bus(seq: u16, mode: u8, bps: u32) -> Vec<u8> {
        let mut body = vec![mode];
        body.extend_from_slice(&bps.to_le_bytes());
        req(SET_BUS, seq, &body)
    }

    fn to_tinyboot(r: &mut Rig, bps: u32) {
        r.send(&set_bus(0, MODE_TINYBOOT, bps));
        r.pump();
        assert!(
            matches!(r.take()[..], [Resp::Done { kind: SET_BUS, .. }]),
            "switched"
        );
    }

    /// TB_EXCHANGE with `cmd` 3, `addr` 0x080400, `flags` 0x01.
    fn tb_req(seq: u16, expect: u8, window_us: u32, data: &[u8]) -> Vec<u8> {
        let mut body = vec![expect];
        body.extend_from_slice(&window_us.to_le_bytes());
        body.extend_from_slice(&[3, 0x00, 0x04, 0x08, 0x01]);
        body.extend_from_slice(data);
        req(TB_EXCHANGE, seq, &body)
    }

    /// A sealed tinyboot frame as it lands on the wire.
    fn tb_wire(cmd: u8, status: u8, addr: u32, flags: u8, data: &[u8]) -> Vec<u8> {
        let [a0, a1, a2, _] = addr.to_le_bytes();
        let [n0, n1] = (data.len() as u16).to_le_bytes();
        let mut f = vec![0xAA, 0x55, cmd, status, a0, a1, a2, flags, n0, n1];
        f.extend_from_slice(data);
        let crc = crc16(CRC_INIT, &f);
        f.extend_from_slice(&crc.to_le_bytes());
        f
    }

    fn info(r: &mut Rig) -> Info {
        r.send(&req(GET_INFO, 0, &[]));
        let [Resp::Done { result, .. }] = &r.take()[..] else {
            panic!("one DONE");
        };
        Info::parse(result).unwrap()
    }

    fn errors(r: &mut Rig) -> Vec<(u16, u8, ErrorCode)> {
        r.take()
            .into_iter()
            .map(|x| match x {
                Resp::Error { seq, kind, code } => (seq, kind, code),
                other => panic!("{other:?}"),
            })
            .collect()
    }

    #[test]
    fn info_reports_the_mode_and_tb_payload() {
        let mut r = tb_rig();
        let i = info(&mut r);
        assert!(i.features.has(Features::TINYBOOT));
        assert_eq!(
            (i.mode, i.max_tb_payload),
            (BusMode::Osc, MAX_TB_PAYLOAD as u16)
        );
        to_tinyboot(&mut r, 115_200);
        let i = info(&mut r);
        assert_eq!(
            (i.mode, i.bps, i.max_tb_payload),
            (BusMode::Tinyboot, 115_200, MAX_TB_PAYLOAD as u16)
        );

        let mut r = rig();
        let i = info(&mut r);
        assert_eq!(
            (i.features.has(Features::TINYBOOT), i.max_tb_payload),
            (false, 0),
            "no feature, no payload"
        );
    }

    #[test]
    fn set_bus_tinyboot_takes_catalog_rates_only() {
        let mut r = tb_rig();
        r.send(&set_bus(1, MODE_TINYBOOT, 115_200));
        r.pump();
        let mut result = vec![MODE_TINYBOOT];
        result.extend_from_slice(&115_200u32.to_le_bytes());
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 1,
                kind: SET_BUS,
                result
            }]
        );
        assert_eq!(r.baud.applied_raw(), [115_200]);

        r.send(&set_bus(2, MODE_TINYBOOT, 115_201));
        r.send(&set_bus(3, 2, 115_200));
        let mut plain = rig();
        plain.send(&set_bus(4, MODE_TINYBOOT, 115_200));
        assert_eq!(
            errors(&mut r),
            [
                (2, SET_BUS, ErrorCode::BadRate),
                (3, SET_BUS, ErrorCode::Unsupported)
            ]
        );
        assert_eq!(errors(&mut plain), [(4, SET_BUS, ErrorCode::Unsupported)]);
        assert_eq!(r.baud.applied_raw(), [115_200], "refusals move nothing");
        assert!(plain.baud.applied_raw().is_empty());
    }

    #[test]
    fn set_bus_to_a_rate_the_adapter_cannot_produce_is_a_bad_rate() {
        let mut r = tb_rig();
        r.baud.refuse_raw();
        r.send(&set_bus(1, MODE_TINYBOOT, 115_200));
        assert_eq!(errors(&mut r), [(1, SET_BUS, ErrorCode::BadRate)]);
        assert_eq!(info(&mut r).mode, BusMode::Osc, "the mode stays");
    }

    #[test]
    fn set_bus_osc_from_tinyboot_mode_returns_to_osc() {
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        // A tinyboot-only rate is no osc rate: the mode stays.
        r.send(&set_bus(1, MODE_OSC, 115_200));
        assert_eq!(errors(&mut r), [(1, SET_BUS, ErrorCode::BadRate)]);
        assert_eq!(info(&mut r).mode, BusMode::Tinyboot);

        r.send(&set_bus(2, MODE_OSC, 1_000_000));
        r.pump();
        let mut result = vec![MODE_OSC];
        result.extend_from_slice(&1_000_000u32.to_le_bytes());
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 2,
                kind: SET_BUS,
                result
            }]
        );
        assert_eq!(r.baud.applied(), [BaudRate::B1000000]);
        let i = info(&mut r);
        assert_eq!((i.mode, i.bps), (BusMode::Osc, 1_000_000));
        r.send(&ping(3, 5));
        assert!(r.take().is_empty(), "osc kinds accepted again");
    }

    #[test]
    fn tinyboot_mode_refuses_osc_and_wire_kinds() {
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        let mut kinds = vec![OSC_EXCHANGE, OSC_RESCUE, OSC_DEADLINE, OSC_STREAM];
        if cfg!(feature = "instrument") {
            kinds.extend(WIRE_SEND..=WIRE_BAUD);
        }
        for kind in kinds {
            r.send(&req(kind, 1, &[]));
            assert_eq!(
                errors(&mut r),
                [(1, kind, ErrorCode::WrongMode)],
                "{kind:#04x}"
            );
        }
        if cfg!(feature = "instrument") {
            r.send(&req(EDGE_DRAIN, 2, &[4]));
            assert!(
                matches!(
                    r.take()[..],
                    [Resp::Done {
                        seq: 2,
                        kind: EDGE_DRAIN,
                        ..
                    }]
                ),
                "edge capture serves both modes"
            );
        }
        assert_eq!(claims(&r), 0, "nothing reached the wire");
    }

    #[test]
    fn osc_mode_refuses_tb_exchange() {
        let mut r = tb_rig();
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        assert_eq!(errors(&mut r), [(1, TB_EXCHANGE, ErrorCode::WrongMode)]);
        assert!(r.wire.log().is_empty());
    }

    #[test]
    fn wrong_mode_outranks_malformed_and_busy() {
        // osc mode, busy: a malformed TB_EXCHANGE.
        let mut r = tb_rig();
        r.send(&ping(1, 5));
        r.send(&req(TB_EXCHANGE, 2, &[9]));
        assert_eq!(errors(&mut r), [(2, TB_EXCHANGE, ErrorCode::WrongMode)]);

        // tinyboot mode, busy: a malformed OSC_RESCUE.
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        r.send(&req(OSC_RESCUE, 2, &[1]));
        assert_eq!(errors(&mut r), [(2, OSC_RESCUE, ErrorCode::WrongMode)]);
    }

    #[test]
    fn unsupported_outranks_wrong_mode() {
        let mut r = rig();
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        assert_eq!(errors(&mut r), [(1, TB_EXCHANGE, ErrorCode::Unsupported)]);

        if !cfg!(feature = "instrument") {
            let mut r = tb_rig();
            to_tinyboot(&mut r, 115_200);
            for kind in WIRE_SEND..=WIRE_BAUD {
                r.send(&req(kind, 2, &[]));
                assert_eq!(
                    errors(&mut r),
                    [(2, kind, ErrorCode::Unsupported)],
                    "{kind:#04x}"
                );
            }
        }
    }

    #[test]
    fn tb_exchange_body_rules() {
        let max = u32::MAX / 2 / <FakeDeadline>::TICKS_PER_US;
        let cases: [(Vec<u8>, ErrorCode); 9] = [
            // Short of the fixed fields.
            (
                req(TB_EXCHANGE, 0, &[EXPECT_ONE, 0x88, 0x13, 0, 0, 3, 0, 4, 8]),
                ErrorCode::Malformed,
            ),
            (tb_req(0, 3, 5_000, &[1]), ErrorCode::Malformed),
            (tb_req(0, EXPECT_NONE, 1, &[1]), ErrorCode::Malformed),
            (tb_req(0, EXPECT_ONE, 0, &[1]), ErrorCode::Malformed),
            (tb_req(0, EXPECT_COLLECT, 0, &[1]), ErrorCode::Malformed),
            (tb_req(0, EXPECT_ONE, max + 1, &[1]), ErrorCode::Malformed),
            (
                tb_req(0, EXPECT_COLLECT, max + 1, &[1]),
                ErrorCode::Malformed,
            ),
            (
                tb_req(0, EXPECT_ONE, 5_000, &[0; MAX_TB_PAYLOAD + 1]),
                ErrorCode::TooLong,
            ),
            (
                tb_req(0, EXPECT_NONE, 0, &[0; MAX_TB_PAYLOAD + 1]),
                ErrorCode::TooLong,
            ),
        ];
        for (record, code) in cases {
            let mut r = tb_rig();
            to_tinyboot(&mut r, 115_200);
            r.send(&record);
            let head = &record[HEADER..record.len().min(HEADER + 10)];
            assert_eq!(errors(&mut r), [(0, TB_EXCHANGE, code)], "{head:?}");
            assert_eq!(claims(&r), 0, "nothing reached the wire");
        }

        // The fitting window and the largest data are accepted.
        for record in [
            tb_req(1, EXPECT_COLLECT, max, &[1]),
            tb_req(1, EXPECT_NONE, 0, &[0; MAX_TB_PAYLOAD]),
        ] {
            let mut r = tb_rig();
            to_tinyboot(&mut r, 115_200);
            r.send(&record);
            assert!(r.take().is_empty(), "accepted");
        }
    }

    #[test]
    fn tb_window_past_the_tick_horizon_is_malformed_ahead_of_busy() {
        let max = u32::MAX / 2 / <FakeDeadline>::TICKS_PER_US;
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        r.send(&tb_req(2, EXPECT_ONE, max + 1, &[1]));
        r.send(&tb_req(3, EXPECT_COLLECT, max + 1, &[1]));
        r.send(&tb_req(4, EXPECT_ONE, max, &[1]));
        assert_eq!(
            errors(&mut r),
            [
                (2, TB_EXCHANGE, ErrorCode::Malformed),
                (3, TB_EXCHANGE, ErrorCode::Malformed),
                (4, TB_EXCHANGE, ErrorCode::Busy)
            ]
        );
    }

    #[test]
    fn tb_exchange_streams_frames_then_done() {
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        r.send(&tb_req(0x42, EXPECT_ONE, 5_000, &[0xDE]));
        assert!(r.take().is_empty(), "no reply yet");
        // Past the switch's quiet: 64 byte-times at 115200 is under 6 ms.
        r.clock.advance(6_000);
        r.pump();
        let sent = r.wire.log();
        assert!(sent.contains(&WireOp::Claim) && !sent.contains(&WireOp::Break));

        r.bus.on_tx_complete();
        r.ring
            .feed(&tb_wire(3, 2, 0x0008_0400, 0x40, &[9, 8, 7, 6]));
        r.pump();
        let got = r.take();
        assert_eq!(
            got[0],
            Resp::Frame {
                seq: 0x42,
                slot: 0,
                bytes: vec![3, 2, 0x00, 0x04, 0x08, 0x40, 9, 8, 7, 6]
            }
        );
        let Resp::Done { seq, kind, result } = &got[1] else {
            panic!("DONE");
        };
        assert_eq!((*seq, *kind, got.len()), (0x42, TB_EXCHANGE, 2));
        let x = Exchange::parse(result).expect("exchange result");
        assert_eq!((x.outcome, x.frames), (Outcome::Complete, 1));
    }

    #[test]
    fn new_session_returns_the_bus_to_osc_mode() {
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        r.reset_session();
        let i = info(&mut r);
        assert_eq!((i.mode, i.bps), (BusMode::Osc, 500_000));
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        assert_eq!(errors(&mut r), [(1, TB_EXCHANGE, ErrorCode::WrongMode)]);
    }
}
