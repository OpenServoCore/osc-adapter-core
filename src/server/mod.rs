//! The protocol server: the chip-agnostic server that bridges pipe records
//! (`osc_adapter_link::record`) to the engine, and the adapter's own size
//! limits, which INFO reports (link sec 4.1). Pipe bytes in, engine commands
//! down, engine events up, records out. Sans-io: the chip (or a test) offers
//! `on_pipe` where the bytes the carrier received and not yet taken are in
//! the engine's frame store, and the server builds records in the slots of
//! a [`RecordSink`]; nothing here knows about USB. A bus request's frame is
//! sent from the bytes of the request itself.
//! Depends on `engine`; the engine never depends on this.

use core::ops::Range;

use osc_protocol::wire::{Id, Inst};
use osc_servo_abi::baud::BaudRate;

use osc_adapter_link::record::{self as rec, ExchangeResult, HEADER, Info, KIND_NONE, SEQ_NONE};
use osc_adapter_link::request::TbExpect;

use osc_bus_controller::engine::shape::InvalidReason;
use osc_bus_controller::engine::{
    BusController, Event, MAX_TB_PAYLOAD, Request, Span, SubmitError, Terminal, window_fits,
};
use osc_bus_controller::traits::{Deadline, Providers};

use crate::records::REQUEST_BUFFER_LEN;

#[cfg_attr(not(feature = "bench"), path = "wire_stub.rs")]
mod wire;

pub use crate::records::{MAX_REQUEST, MAX_RESPONSE, RecordSink};
pub use osc_bus_controller::traits::DRAIN_MAX;
// A tinyboot FRAME at the largest data fits a response.
const _: () = assert!(HEADER + 1 + 6 + MAX_TB_PAYLOAD <= MAX_RESPONSE);
/// Largest WIRE_BURST frame train: a whole request less its header.
pub const WIRE_BURST_STREAM_MAX: usize = MAX_REQUEST - HEADER;

/// Returns the length of a record built in a sink's room, or 0, which
/// queues nothing, for a record that did not fit. Every record fits in
/// [`MAX_RESPONSE`] bytes, so the 0 does not occur.
fn built(record: Result<&[u8], rec::Error>) -> usize {
    record.map_or(0, <[u8]>::len)
}

/// An adapter-level action a request asked for: nothing the engine serves,
/// everything the chip must. The server queues it (answering on the pipe);
/// the chip drains via [`ProtocolServer::take_adapter_request`] and acts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdapterRequest {
    /// Flush the pipe, disarm the resident bootloader's arm flag, reset.
    EnterBootloader,
    /// Drive the DUT power rails to this absolute state. A rail the board
    /// lacks ([`Rails::present`]) is always false.
    SetRails { v3v3: bool, v5: bool },
}

/// The board's target power rails, in the bits of the RAILS request: bit 0
/// is 3V3, bit 1 is 5V (link sec 4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rails {
    /// The rails the board has. A RAILS request leaves the others off.
    pub present: u8,
    /// The rails the board turns on at boot, before any request.
    pub boot: u8,
}

/// The bus request the engine is working on: its DONE echoes the kind and
/// takes the kind's result layout.
#[derive(Clone, Copy)]
struct Active {
    seq: u16,
    kind: u8,
}

/// Adapter-level state the server owns: the chip requests not yet taken
/// plus the rails mirror (the server is the rails' only writer after boot,
/// so masked sets compose against it). Each request is a flag of its own,
/// because one delivery may answer both before the chip takes either.
struct AdapterState {
    /// The mirror changed since the chip last took a `SetRails`.
    rails_dirty: bool,
    enter_loader: bool,
    rails: u8,
    rails_present: u8,
    diag: rec::Diag,
    uptime_ticks: u64,
}

pub struct ProtocolServer {
    /// A framing breach (link sec 3.3) left the stream without a resync
    /// point: every pipe byte is ignored until the next session.
    breached: bool,
    features: u16,
    /// The bus mode (link sec 5), `MODE_OSC` until a SET_BUS moves it.
    mode: u8,
    active: Option<Active>,
    adapter: AdapterState,
}

impl ProtocolServer {
    /// `features`: what the chip has (`FEATURE_RAILS`, `FEATURE_ADAPTER_IAP`,
    /// `FEATURE_TINYBOOT`).
    /// The server adds `FEATURE_INSTRUMENT` when it serves the instrument
    /// kinds and drops any bit it has no handler for. `rails` is the board's
    /// rails and their state at boot, which RAILS reports until a request
    /// changes it.
    pub fn new(features: u16, rails: Rails) -> Self {
        let instrument = if cfg!(feature = "bench") {
            rec::FEATURE_INSTRUMENT
        } else {
            0
        };
        Self {
            breached: false,
            features: features
                & (rec::FEATURE_RAILS | rec::FEATURE_ADAPTER_IAP | rec::FEATURE_TINYBOOT)
                | instrument,
            mode: rec::MODE_OSC,
            active: None,
            adapter: AdapterState {
                rails_dirty: false,
                enter_loader: false,
                rails: rails.boot & rails.present,
                rails_present: rails.present,
                diag: rec::Diag::default(),
                uptime_ticks: 0,
            },
        }
    }

    /// Install the chip's boot diagnostics; every INFO carries them.
    pub fn set_diag(&mut self, diag: rec::Diag) {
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
            Some(AdapterRequest::EnterBootloader)
        } else {
            None
        }
    }

    /// A new host session opened on the pipe (link sec 2): cancel the
    /// outstanding op, so the new session finds the bus free and in osc mode
    /// (the cancel returns a non-osc rate to 500000). The carrier drops its
    /// own unsent bytes and the start of a request it holds.
    /// Adapter state (rails, diag, uptime) and the engine's fleet-facing
    /// state are the bus's, not the session's, and persist.
    pub fn reset_session<P: Providers>(&mut self, bus: &mut BusController<P>) {
        self.breached = false;
        self.active = None;
        self.mode = rec::MODE_OSC;
        bus.cancel();
    }

    /// Serves the whole requests at the front of `bytes` and returns how
    /// many bytes it took. `bytes` are where the pipe's bytes not yet taken
    /// are in the bus's frame store, in the order received, and they are
    /// parsed where they are. A request drives the engine and answers into
    /// `sink`, and it is taken only while `sink` has a slot for its answer
    /// (link sec 3.2). The server stops short at a request the sink has no
    /// slot for, or at the start of a request whose rest has not arrived.
    /// The caller offers the bytes left again, with the rest of the request
    /// behind them. After a framing breach every byte is taken and ignored.
    ///
    /// A bus request's frame is sent from the request's own bytes, with its
    /// CRC in the two bytes behind the request when nothing follows it in
    /// `bytes`. [`BusController::held`] names the bytes the bus still sends from.
    pub fn on_pipe<P: Providers>(
        &mut self,
        bytes: Range<usize>,
        bus: &mut BusController<P>,
        sink: &mut impl RecordSink,
    ) -> usize {
        let mut at = bytes.start;
        while at < bytes.end && !self.breached {
            let mut n = 0;
            if !sink.record(|out| {
                let (taken, record) = self.take(at..bytes.end, bus, out);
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
        if self.breached {
            bytes.len()
        } else {
            at - bytes.start
        }
    }

    /// Drain engine events into records while `sink` has room. Call freely
    /// (idle loop, after ISR wakes, after `on_pipe`).
    pub fn pump<P: Providers>(&mut self, bus: &mut BusController<P>, sink: &mut impl RecordSink) {
        let mut idle = false;
        while !idle && sink.record(|out| self.pump_one(bus, out, &mut idle)) {}
    }

    /// Builds the record of the next engine event in `out` and returns its
    /// length. Sets `idle` when no event waits.
    fn pump_one<P: Providers>(
        &mut self,
        bus: &mut BusController<P>,
        out: &mut [u8],
        idle: &mut bool,
    ) -> usize {
        built(match bus.poll() {
            Some(Event::Status {
                slot,
                id,
                inst,
                payload,
            }) => {
                let seq = self.active.map_or(SEQ_NONE, |a| a.seq);
                rec::osc_frame(out, seq, slot, id.as_byte(), inst.as_byte(), payload)
            }
            Some(Event::TbFrame {
                slot,
                cmd,
                status,
                addr,
                flags,
                data,
            }) => {
                let seq = self.active.map_or(SEQ_NONE, |a| a.seq);
                rec::tb_frame(out, seq, slot, cmd, status, addr, flags, data)
            }
            Some(Event::Done(t)) => {
                let a = self.take_active();
                let (mode, bps) = (self.mode, bus.bps());
                rec::done(out, a.seq, a.kind, |r| match a.kind {
                    rec::SET_BUS => {
                        let [b0, b1, b2, b3] = bps.to_le_bytes();
                        *r.first_chunk_mut().ok_or(rec::Error::DoesNotFit)? =
                            [mode, b0, b1, b2, b3];
                        Ok(5)
                    }
                    rec::OSC_DEADLINE => Ok(0),
                    _ => exchange_result(&t).write(r),
                })
            }
            Some(Event::WireDone { tick }) => {
                let a = self.take_active();
                rec::done(out, a.seq, a.kind, |r| {
                    if a.kind == rec::WIRE_BAUD {
                        return Ok(0);
                    }
                    *r.first_chunk_mut().ok_or(rec::Error::DoesNotFit)? = tick.to_le_bytes();
                    Ok(4)
                })
            }
            None => {
                *idle = true;
                return 0;
            }
        })
    }

    /// Serves the request at the front of `bytes` if it is whole. Returns
    /// the bytes it took, 0 while the request is not whole, and the length
    /// of the record built in `out`, 0 for none.
    fn take<P: Providers>(
        &mut self,
        bytes: Range<usize>,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> (usize, usize) {
        let avail = bytes.len();
        let b = bus.store(bytes.clone());
        let Some(len) = b.get(..2) else {
            return (0, 0);
        };
        let len = 2 + u16::from_le_bytes([len[0], len[1]]) as usize;
        if !(HEADER..=MAX_REQUEST).contains(&len) {
            self.breached = true;
            return (2, error(out, SEQ_NONE, KIND_NONE, rec::ERR_FRAMING));
        }
        let Some(request) = b.get(..len) else {
            return (0, 0);
        };
        let (kind, seq) = (request[2], u16::from_le_bytes([request[3], request[4]]));
        let body = Span {
            at: bytes.start + HEADER,
            len: len - HEADER,
        };
        // With nothing behind the request the CRC goes behind it, so the
        // store needs the room.
        let followed = len < avail || bytes.start + len + 2 > REQUEST_BUFFER_LEN;
        let record = self.request(kind, seq, body, followed, bus, out);
        (len, record)
    }
}

/// The exchange result (link sec 6.2) a terminal reports.
fn exchange_result(t: &Terminal) -> ExchangeResult {
    ExchangeResult {
        outcome: t.outcome,
        tick: t.tick,
        frames: t.evidence.statuses,
        garble: t.evidence.garble,
        trailing: t.evidence.garble_after_last_frame,
        laps: t.evidence.laps,
    }
}

/// Answered at once whether or not the bus is busy (link sec 3.1); every
/// other kind is a bus request.
fn is_immediate(kind: u8) -> bool {
    matches!(
        kind,
        rec::GET_INFO | rec::RAILS | rec::EDGE_DRAIN | rec::CAPTURE_RESET | rec::ADAPTER_PANIC
    )
}

/// The INFO feature bit a kind needs (0 = none); `None` for an unassigned
/// kind.
fn feature_of(kind: u8) -> Option<u16> {
    Some(match kind {
        rec::GET_INFO | rec::SET_BUS | rec::OSC_EXCHANGE | rec::OSC_RESCUE | rec::OSC_DEADLINE => 0,
        rec::RAILS => rec::FEATURE_RAILS,
        rec::ADAPTER_IAP => rec::FEATURE_ADAPTER_IAP,
        rec::TB_EXCHANGE => rec::FEATURE_TINYBOOT,
        rec::WIRE_SEND..=rec::ADAPTER_PANIC => rec::FEATURE_INSTRUMENT,
        _ => return None,
    })
}

/// Whether the bus mode admits a kind (link sec 5): the osc kinds and the
/// wire ops, which all start with a break, only in osc mode; TB_EXCHANGE
/// only in tinyboot mode.
fn mode_admits(mode: u8, kind: u8) -> bool {
    if rec::OSC_KINDS.contains(&kind) || rec::WIRE_OPS.contains(&kind) {
        mode == rec::MODE_OSC
    } else if kind == rec::TB_EXCHANGE {
        mode == rec::MODE_TINYBOOT
    } else {
        true
    }
}

pub(super) fn invalid_code(r: InvalidReason) -> u8 {
    match r {
        InvalidReason::BadId => rec::ERR_BAD_ID,
        InvalidReason::BadInst => rec::ERR_BAD_INST,
        InvalidReason::BadPayload => rec::ERR_BAD_PAYLOAD,
        InvalidReason::TooLong => rec::ERR_TOO_LONG,
        InvalidReason::BadRate => rec::ERR_BAD_RATE,
    }
}

/// A non-instrument request whose body parsed.
enum Req {
    Info,
    Rails { state: u8, mask: u8 },
    AdapterIap,
    SetBus { mode: u8, bps: u32 },
    Engine(Request),
}

/// Bytes of an OSC_EXCHANGE body ahead of the payload: `flags id inst
/// window_us`.
const EXCHANGE_FIELDS: usize = 7;
/// Bytes of a TB_EXCHANGE body ahead of the data: `expect window_us cmd
/// addr flags`.
const TB_FIELDS: usize = 10;

/// Parse a body exactly; `Err` carries the ERROR code. `body` is at `at` in
/// the frame store, and a payload is named by where it is there.
fn parse<D: Deadline>(kind: u8, body: &[u8], at: usize, features: u16) -> Result<Req, u8> {
    const RAIL_BITS: u8 = 0b11;
    let malformed = Err(rec::ERR_MALFORMED);
    let tail = |fields: usize| Span {
        at: at + fields,
        len: body.len() - fields,
    };
    match (kind, body) {
        (rec::GET_INFO, []) => Ok(Req::Info),
        (rec::RAILS, &[state, mask]) if (state | mask) & !RAIL_BITS == 0 => {
            Ok(Req::Rails { state, mask })
        }
        (rec::ADAPTER_IAP, []) => Ok(Req::AdapterIap),
        (rec::SET_BUS, &[mode, b0, b1, b2, b3]) => match mode {
            rec::MODE_TINYBOOT if features & rec::FEATURE_TINYBOOT == 0 => {
                Err(rec::ERR_UNSUPPORTED)
            }
            rec::MODE_OSC | rec::MODE_TINYBOOT => Ok(Req::SetBus {
                mode,
                bps: u32::from_le_bytes([b0, b1, b2, b3]),
            }),
            _ => malformed,
        },
        (rec::OSC_EXCHANGE, &[flags, id, inst, w0, w1, w2, w3, ..]) => {
            let window_us = u32::from_le_bytes([w0, w1, w2, w3]);
            let stream_window_us = match flags {
                rec::EXCHANGE_STREAM if window_fits::<D>(window_us) => Some(window_us),
                0 if window_us == 0 => None,
                _ => return malformed,
            };
            Ok(Req::Engine(Request::Exchange {
                id: Id::new(id),
                inst: Inst::from_byte(inst),
                payload: tail(EXCHANGE_FIELDS),
                stream_window_us,
            }))
        }
        (rec::OSC_RESCUE, []) => Ok(Req::Engine(Request::Rescue)),
        (rec::TB_EXCHANGE, &[expect, w0, w1, w2, w3, cmd, a0, a1, a2, flags, ..]) => {
            let window_us = u32::from_le_bytes([w0, w1, w2, w3]);
            let expect = match (expect, window_us) {
                (rec::EXPECT_NONE, 0) => TbExpect::None,
                (_, 0) => return malformed,
                _ if !window_fits::<D>(window_us) => return malformed,
                (rec::EXPECT_ONE, _) => TbExpect::One,
                (rec::EXPECT_COLLECT, _) => TbExpect::Collect,
                _ => return malformed,
            };
            Ok(Req::Engine(Request::TbExchange {
                cmd,
                addr: u32::from_le_bytes([a0, a1, a2, 0]),
                flags,
                data: tail(TB_FIELDS),
                expect,
                window_us,
            }))
        }
        (rec::OSC_DEADLINE, &[u0, u1]) => Ok(Req::Engine(Request::SetResponseDeadline {
            us: u16::from_le_bytes([u0, u1]),
        })),
        _ => malformed,
    }
}

/// Moves a payload down 2 bytes inside its own request, so the frame's CRC
/// lands on the request's last two bytes and not on the request behind it.
fn make_room<P: Providers>(req: Request, bus: &mut BusController<P>) -> Request {
    let down = |p: Span, bus: &mut BusController<P>| {
        bus.store(p.at - 2..p.end()).copy_within(2.., 0);
        Span {
            at: p.at - 2,
            len: p.len,
        }
    };
    match req {
        Request::Exchange {
            id,
            inst,
            payload,
            stream_window_us,
        } => Request::Exchange {
            id,
            inst,
            payload: down(payload, bus),
            stream_window_us,
        },
        Request::TbExchange {
            cmd,
            addr,
            flags,
            data,
            expect,
            window_us,
        } => Request::TbExchange {
            cmd,
            addr,
            flags,
            data: down(data, bus),
            expect,
            window_us,
        },
        other => other,
    }
}

impl ProtocolServer {
    fn take_active(&mut self) -> Active {
        self.active.take().unwrap_or(Active {
            seq: SEQ_NONE,
            kind: KIND_NONE,
        })
    }

    /// One complete request: `body` follows the header, and `followed`
    /// tells whether more bytes follow the request. Returns the length of
    /// the answer built in `out`, 0 when the answer comes later.
    fn request<P: Providers>(
        &mut self,
        kind: u8,
        seq: u16,
        body: Span,
        followed: bool,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> usize {
        let Some(need) = feature_of(kind) else {
            return error(out, seq, kind, rec::ERR_UNKNOWN_KIND);
        };
        if self.features & need != need {
            return error(out, seq, kind, rec::ERR_UNSUPPORTED);
        }
        if !mode_admits(self.mode, kind) {
            return error(out, seq, kind, rec::ERR_WRONG_MODE);
        }
        if need == rec::FEATURE_INSTRUMENT {
            let record = wire::handle(kind, seq, body, bus, out);
            if record == 0 {
                self.active = Some(Active { seq, kind });
            }
            return record;
        }
        let bytes = bus.store(body.at..body.end());
        let req = match parse::<P::Deadline>(kind, bytes, body.at, self.features) {
            Ok(req) => req,
            Err(code) => return error(out, seq, kind, code),
        };
        if !is_immediate(kind) && bus.busy() {
            return error(out, seq, kind, rec::ERR_BUSY);
        }
        match req {
            Req::Info => {
                let ticks_per_ms = P::Deadline::TICKS_PER_US as u64 * 1_000;
                let info = Info {
                    features: self.features,
                    ticks_per_us: P::Deadline::TICKS_PER_US,
                    max_request: MAX_REQUEST as u16,
                    max_response: MAX_RESPONSE as u16,
                    max_tb_payload: if self.features & rec::FEATURE_TINYBOOT != 0 {
                        MAX_TB_PAYLOAD as u16
                    } else {
                        0
                    },
                    mode: self.mode,
                    bps: bus.bps(),
                    deadline_us: bus.response_deadline_us(),
                    diag: rec::Diag {
                        uptime_ms: (self.adapter.uptime_ticks / ticks_per_ms) as u32,
                        ..self.adapter.diag
                    },
                };
                built(rec::done(out, seq, kind, |r| info.write(r)))
            }
            Req::Rails { state, mask } => {
                let a = &mut self.adapter;
                let mask = mask & a.rails_present;
                a.rails = (a.rails & !mask) | (state & mask);
                a.rails_dirty |= mask != 0;
                let rails = a.rails;
                built(rec::done(out, seq, kind, |r| {
                    *r.first_mut().ok_or(rec::Error::DoesNotFit)? = rails;
                    Ok(1)
                }))
            }
            Req::AdapterIap => {
                self.adapter.enter_loader = true;
                built(rec::done(out, seq, kind, |_| Ok(0)))
            }
            Req::SetBus { mode, bps } => {
                let defined = match mode {
                    rec::MODE_OSC => BaudRate::from_hz(bps).is_some(),
                    _ => rec::TB_RATES.contains(&bps),
                };
                if !defined {
                    return error(out, seq, kind, rec::ERR_BAD_RATE);
                }
                let record = self.submit(seq, kind, Request::BusBaud { bps }, bus, out);
                if record == 0 {
                    self.mode = mode;
                }
                record
            }
            Req::Engine(req) => {
                let req = if followed { make_room(req, bus) } else { req };
                self.submit(seq, kind, req, bus, out)
            }
        }
    }

    /// Returns the length of the ERROR built in `out`, 0 when the engine
    /// took the command.
    fn submit<P: Providers>(
        &mut self,
        seq: u16,
        kind: u8,
        req: Request,
        bus: &mut BusController<P>,
        out: &mut [u8],
    ) -> usize {
        let code = match bus.submit(req) {
            Ok(()) => {
                self.active = Some(Active { seq, kind });
                return 0;
            }
            Err(SubmitError::Busy) => rec::ERR_BUSY,
            Err(SubmitError::Invalid(r)) => invalid_code(r),
        };
        error(out, seq, kind, code)
    }
}

/// Builds an ERROR in `out` and returns its length.
fn error(out: &mut [u8], seq: u16, kind: u8, code: u8) -> usize {
    built(rec::error(out, seq, kind, code))
}

#[cfg(test)]
mod tests {
    use std::vec;
    use std::vec::Vec;

    use osc_protocol::wire::{Opcode, ResultCode};

    use super::*;
    use crate::testutil::server::Rig;
    use crate::testutil::server::{BOARD_RAILS, Resp, ping, req, rig, stream_arm};
    use osc_adapter_link::record::*;
    use osc_bus_controller::engine::tb_framer::tb_crc;
    use osc_bus_controller::testutil::{FakeDeadline, WireOp, sealed_status};

    /// The adapter's chip features as the rig's server holds them.
    const CHIP: u16 = FEATURE_RAILS | FEATURE_ADAPTER_IAP;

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
        let mut taken = r.server.on_pipe(0..packet.len(), &mut r.bus, &mut sink);
        assert!(taken < packet.len(), "the queue fills first");
        while taken < packet.len() {
            // The host reads the queue empty, the packet is offered again.
            sink.free = 4096;
            taken += r.server.on_pipe(taken..packet.len(), &mut r.bus, &mut sink);
        }
        assert_eq!(
            sink.refused, 0,
            "every request draws one DONE (link sec 3.2)"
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
        let info = Info::parse(result).expect("INFO result");
        let instrument = if cfg!(feature = "bench") {
            FEATURE_INSTRUMENT
        } else {
            0
        };
        assert_eq!(
            info,
            Info {
                features: CHIP | instrument,
                ticks_per_us: 1,
                max_request: MAX_REQUEST as u16,
                max_response: MAX_RESPONSE as u16,
                max_tb_payload: 0,
                mode: MODE_OSC,
                bps: 1_000_000,
                deadline_us: 1000,
                diag: Diag::default(),
            }
        );
    }

    #[test]
    fn features_the_server_cannot_serve_are_not_reported() {
        let mut r = rig();
        r.server = ProtocolServer::new(0xFFFF, BOARD_RAILS);
        r.send(&req(GET_INFO, 0, &[]));
        let [Resp::Done { result, .. }] = &r.take()[..] else {
            panic!("one DONE");
        };
        let features = Info::parse(result).unwrap().features;
        assert_eq!(
            features & !FEATURE_INSTRUMENT,
            CHIP | FEATURE_TINYBOOT,
            "no bit 4+"
        );
    }

    #[test]
    fn info_carries_diag_and_live_uptime() {
        let mut r = rig();
        let diag = Diag {
            reset: RESET_IWDG,
            phase: PHASE_PUMP,
            crash_seq: 3,
            cause: 5,
            pc: 0x2a1c,
            addr: 0x2000_4000,
            hse_fail: 1,
            resets: 4,
            uptime_ms: 0,
        };
        r.server.set_diag(diag);
        r.server.set_uptime_ticks(5_000_000_123);
        r.send(&req(GET_INFO, 0, &[]));
        let [Resp::Done { result, .. }] = &r.take()[..] else {
            panic!("one DONE");
        };
        let info = Info::parse(result).unwrap();
        assert_eq!(
            info.diag,
            Diag {
                uptime_ms: 5_000_000,
                ..diag
            },
            "1 tick/us"
        );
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
        let x = ExchangeResult::parse(result).expect("exchange result");
        assert_eq!(x.outcome, osc_adapter_link::request::Outcome::Complete);
        assert_eq!(x.frames, 1);

        // Retired: the next exchange is accepted.
        r.send(&ping(0x1235, 5));
        assert!(r.take().is_empty(), "accepted, no ERROR");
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
        assert_eq!(*kind, OSC_EXCHANGE);
        assert_eq!(ExchangeResult::parse(result).unwrap().frames, 3);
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
            ExchangeResult::parse(result).unwrap().outcome,
            osc_adapter_link::request::Outcome::Timeout { slot: 0 }
        );
    }

    #[test]
    fn exchange_body_checks() {
        let inst = Inst::instruction(Opcode::Ping, 0).as_byte();
        let cases: [(&[u8], u8); 5] = [
            // Short of the fixed fields.
            (&[0, 5, inst, 0, 0, 0], ERR_MALFORMED),
            // A window without STREAM.
            (&[0, 5, inst, 1, 0, 0, 0], ERR_MALFORMED),
            // A reserved flag bit.
            (&[0x02, 5, inst, 0, 0, 0, 0], ERR_MALFORMED),
            (&[0, 0, inst, 0, 0, 0, 0], ERR_BAD_ID),
            (
                &[
                    0,
                    5,
                    Inst::status(ResultCode::Ok, false).as_byte(),
                    0,
                    0,
                    0,
                    0,
                ],
                ERR_BAD_INST,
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
        r.send(&req(OSC_EXCHANGE, 1, &[0, 5, inst, 0, 0, 0, 0, 1]));
        let mut body = vec![
            0,
            5,
            Inst::instruction(Opcode::Write, 0).as_byte(),
            0,
            0,
            0,
            0,
        ];
        body.extend_from_slice(&[0; 300]);
        r.send(&req(OSC_EXCHANGE, 2, &body));
        let codes: Vec<u8> = r
            .take()
            .iter()
            .map(|x| match x {
                Resp::Error { code, .. } => *code,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(codes, [ERR_BAD_PAYLOAD, ERR_TOO_LONG]);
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
            kind: OSC_EXCHANGE,
            code,
        };
        assert_eq!(
            r.take(),
            [
                err(1, ERR_MALFORMED),
                err(3, ERR_MALFORMED),
                err(4, ERR_BUSY)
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
            code: ERR_BUSY,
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
        for kind in [0x03, 0x11, 0x23, 0x31, 0x68, 0x7F, 0x80, 0xFF] {
            r.send(&req(kind, 1, &[]));
            assert_eq!(
                r.take(),
                [Resp::Error {
                    seq: 1,
                    kind,
                    code: ERR_UNKNOWN_KIND
                }],
                "kind {kind:#04x}"
            );
        }
        let mut unsupported = vec![RAILS, ADAPTER_IAP, TB_EXCHANGE];
        if !cfg!(feature = "bench") {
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
                    code: ERR_UNSUPPORTED
                }],
                "kind {kind:#04x}"
            );
        }
        assert!(r.wire.log().is_empty());
    }

    #[cfg(not(feature = "bench"))]
    #[test]
    fn adapter_panic_is_unsupported_without_bench() {
        let mut r = rig();
        r.send(&req(ADAPTER_PANIC, 3, &[]));
        assert_eq!(
            r.take(),
            [Resp::Error {
                seq: 3,
                kind: ADAPTER_PANIC,
                code: ERR_UNSUPPORTED
            }]
        );
        r.send(&req(GET_INFO, 4, &[]));
        assert!(matches!(r.take()[..], [Resp::Done { seq: 4, .. }]));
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
                    code: ERR_UNKNOWN_KIND
                },
                Resp::Error {
                    seq: 3,
                    kind: OSC_RESCUE,
                    code: ERR_MALFORMED
                },
            ],
            "MALFORMED ahead of BUSY"
        );
    }

    #[test]
    fn malformed_bodies() {
        let cases: [(u8, &[u8]); 9] = [
            (GET_INFO, &[0]),
            (RAILS, &[1]),
            (RAILS, &[1, 1, 1]),
            (RAILS, &[0b100, 0b11]),
            (ADAPTER_IAP, &[0]),
            (SET_BUS, &[MODE_OSC, 0x20, 0xA1, 0x07]),
            (SET_BUS, &[2, 0x20, 0xA1, 0x07, 0]),
            (OSC_RESCUE, &[0]),
            (OSC_DEADLINE, &[1, 2, 3]),
        ];
        for (kind, body) in cases {
            let mut r = rig();
            r.send(&req(kind, 7, body));
            assert_eq!(
                r.take(),
                [Resp::Error {
                    seq: 7,
                    kind,
                    code: ERR_MALFORMED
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
                    code: ERR_BAD_RATE
                },
                Resp::Error {
                    seq: 2,
                    kind: SET_BUS,
                    code: ERR_UNSUPPORTED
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

        r.send(&req(OSC_RESCUE, 0x0B, &[]));
        assert_eq!(r.wire.log()[..2], [WireOp::Claim, WireOp::HoldLow]);
        r.clock.advance(1_000);
        r.pump();
        let [Resp::Done { seq, kind, result }] = &r.take()[..] else {
            panic!("one DONE");
        };
        assert_eq!((*seq, *kind), (0x0B, OSC_RESCUE));
        let x = ExchangeResult::parse(result).unwrap();
        assert_eq!(
            (x.outcome, x.tick),
            (osc_adapter_link::request::Outcome::Sent, 1_000)
        );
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
        r.server = ProtocolServer::new(FEATURE_RAILS, rails);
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
            Some(AdapterRequest::EnterBootloader)
        );
        assert_eq!(r.server.take_adapter_request(), None, "drained");
        assert!(r.wire.log().is_empty(), "nothing reaches the bus");
    }

    #[test]
    fn a_rails_request_behind_adapter_iap_gives_both_rails_first() {
        let mut r = rig();
        let mut bytes = req(ADAPTER_IAP, 1, &[]);
        bytes.extend(req(RAILS, 2, &[0b00, 0b01]));
        r.send(&bytes);
        let got = r.take();
        assert_eq!(got.len(), 2, "both answered DONE: {got:?}");
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::SetRails {
                v3v3: false,
                v5: true
            })
        );
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::EnterBootloader),
            "the DONE of ADAPTER_IAP was sent, so the loader request survives"
        );
        assert_eq!(r.server.take_adapter_request(), None, "drained");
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
            Some(AdapterRequest::EnterBootloader)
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
        let mut body = vec![0, 5, inst.as_byte(), 0, 0, 0, 0];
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
        // `ID LEN INST` over the window's last three bytes, the CRC in the
        // two bytes behind the request: no payload byte moved.
        let start = HEADER + 4;
        assert_eq!(r.store.in_flight(), Some(start..request.len() + 2));
        assert_eq!(sent(&r), [frame]);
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
                Some(HEADER + 2..request.len()),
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
                code: ERR_MALFORMED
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
                    code: ERR_FRAMING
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
        r.server = ProtocolServer::new(CHIP | FEATURE_TINYBOOT, BOARD_RAILS);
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
        let crc = tb_crc(0xFFFF, &f);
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

    fn errors(r: &mut Rig) -> Vec<(u16, u8, u8)> {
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
        assert_eq!(i.features & FEATURE_TINYBOOT, FEATURE_TINYBOOT);
        assert_eq!(
            (i.mode, i.max_tb_payload),
            (MODE_OSC, MAX_TB_PAYLOAD as u16)
        );
        to_tinyboot(&mut r, 115_200);
        let i = info(&mut r);
        assert_eq!(
            (i.mode, i.bps, i.max_tb_payload),
            (MODE_TINYBOOT, 115_200, MAX_TB_PAYLOAD as u16)
        );

        let mut r = rig();
        let i = info(&mut r);
        assert_eq!(
            (i.features & FEATURE_TINYBOOT, i.max_tb_payload),
            (0, 0),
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
            [(2, SET_BUS, ERR_BAD_RATE), (3, SET_BUS, ERR_MALFORMED)]
        );
        assert_eq!(errors(&mut plain), [(4, SET_BUS, ERR_UNSUPPORTED)]);
        assert_eq!(r.baud.applied_raw(), [115_200], "refusals move nothing");
        assert!(plain.baud.applied_raw().is_empty());
    }

    #[test]
    fn set_bus_to_a_rate_the_adapter_cannot_produce_is_a_bad_rate() {
        let mut r = tb_rig();
        r.baud.refuse_raw();
        r.send(&set_bus(1, MODE_TINYBOOT, 115_200));
        assert_eq!(errors(&mut r), [(1, SET_BUS, ERR_BAD_RATE)]);
        assert_eq!(info(&mut r).mode, MODE_OSC, "the mode stays");
    }

    #[test]
    fn set_bus_osc_from_tinyboot_mode_returns_to_osc() {
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        // A tinyboot-only rate is no osc rate: the mode stays.
        r.send(&set_bus(1, MODE_OSC, 115_200));
        assert_eq!(errors(&mut r), [(1, SET_BUS, ERR_BAD_RATE)]);
        assert_eq!(info(&mut r).mode, MODE_TINYBOOT);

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
        assert_eq!((i.mode, i.bps), (MODE_OSC, 1_000_000));
        r.send(&ping(3, 5));
        assert!(r.take().is_empty(), "osc kinds accepted again");
    }

    #[test]
    fn tinyboot_mode_refuses_osc_and_wire_kinds() {
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        let mut kinds = vec![OSC_EXCHANGE, OSC_RESCUE, OSC_DEADLINE];
        if cfg!(feature = "bench") {
            kinds.extend(WIRE_SEND..=WIRE_BAUD);
        }
        for kind in kinds {
            r.send(&req(kind, 1, &[]));
            assert_eq!(errors(&mut r), [(1, kind, ERR_WRONG_MODE)], "{kind:#04x}");
        }
        if cfg!(feature = "bench") {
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
        assert_eq!(errors(&mut r), [(1, TB_EXCHANGE, ERR_WRONG_MODE)]);
        assert!(r.wire.log().is_empty());
    }

    #[test]
    fn wrong_mode_outranks_malformed_and_busy() {
        // osc mode, busy: a malformed TB_EXCHANGE.
        let mut r = tb_rig();
        r.send(&ping(1, 5));
        r.send(&req(TB_EXCHANGE, 2, &[9]));
        assert_eq!(errors(&mut r), [(2, TB_EXCHANGE, ERR_WRONG_MODE)]);

        // tinyboot mode, busy: a malformed OSC_RESCUE.
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        r.send(&req(OSC_RESCUE, 2, &[1]));
        assert_eq!(errors(&mut r), [(2, OSC_RESCUE, ERR_WRONG_MODE)]);
    }

    #[test]
    fn unsupported_outranks_wrong_mode() {
        let mut r = rig();
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        assert_eq!(errors(&mut r), [(1, TB_EXCHANGE, ERR_UNSUPPORTED)]);

        if !cfg!(feature = "bench") {
            let mut r = tb_rig();
            to_tinyboot(&mut r, 115_200);
            for kind in WIRE_SEND..=WIRE_BAUD {
                r.send(&req(kind, 2, &[]));
                assert_eq!(errors(&mut r), [(2, kind, ERR_UNSUPPORTED)], "{kind:#04x}");
            }
        }
    }

    #[test]
    fn tb_exchange_body_rules() {
        let max = u32::MAX / 2 / <FakeDeadline>::TICKS_PER_US;
        let cases: [(Vec<u8>, u8); 9] = [
            // Short of the fixed fields.
            (
                req(TB_EXCHANGE, 0, &[EXPECT_ONE, 0x88, 0x13, 0, 0, 3, 0, 4, 8]),
                ERR_MALFORMED,
            ),
            (tb_req(0, 3, 5_000, &[1]), ERR_MALFORMED),
            (tb_req(0, EXPECT_NONE, 1, &[1]), ERR_MALFORMED),
            (tb_req(0, EXPECT_ONE, 0, &[1]), ERR_MALFORMED),
            (tb_req(0, EXPECT_COLLECT, 0, &[1]), ERR_MALFORMED),
            (tb_req(0, EXPECT_ONE, max + 1, &[1]), ERR_MALFORMED),
            (tb_req(0, EXPECT_COLLECT, max + 1, &[1]), ERR_MALFORMED),
            (
                tb_req(0, EXPECT_ONE, 5_000, &[0; MAX_TB_PAYLOAD + 1]),
                ERR_TOO_LONG,
            ),
            (
                tb_req(0, EXPECT_NONE, 0, &[0; MAX_TB_PAYLOAD + 1]),
                ERR_TOO_LONG,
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
        let x = ExchangeResult::parse(result).expect("exchange result");
        assert_eq!(
            (x.outcome, x.frames),
            (osc_adapter_link::request::Outcome::Complete, 1)
        );
    }

    #[test]
    fn new_session_returns_the_bus_to_osc_mode() {
        let mut r = tb_rig();
        to_tinyboot(&mut r, 115_200);
        r.reset_session();
        let i = info(&mut r);
        assert_eq!((i.mode, i.bps), (MODE_OSC, 500_000));
        r.send(&tb_req(1, EXPECT_ONE, 5_000, &[1]));
        assert_eq!(errors(&mut r), [(1, TB_EXCHANGE, ERR_WRONG_MODE)]);
    }
}
