//! The instrument kinds (adapter-protocol sec 9): raw wire ops, edge-capture
//! drains and the panic request, served off the engine's side door. A
//! same-shaped stub without `instrument`, so the server carries no cfg.

use osc_adapter_protocol::code::ErrorCode;
use osc_adapter_protocol::kind;
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::response;
use osc_adapter_protocol::result::{EdgeLists, Released};

use osc_bus_controller::engine::{BusController, InvalidReason, Span, SubmitError};
use osc_bus_controller::traits::{EdgeCapture, InstrumentProviders};

use super::{DRAIN_MAX, built};

/// A parsed instrument request. The bytes an op sends are named by where
/// they are in the frame store.
pub(super) enum Op {
    Send(Span),
    Burst(Span),
    Pulse(u16),
    Train {
        gap_us: u16,
        breaks: u8,
        announce: Span,
    },
    Baud(u32),
    Drain(u8),
    Reset,
    Panic,
}

/// The op of an instrument request whose variable end is at `tail`.
pub(super) fn op(r: &Request<'_>, tail: Span) -> Result<Op, ErrorCode> {
    Ok(match *r {
        Request::WireSend { .. } => Op::Send(tail),
        Request::WireBurst { .. } => Op::Burst(tail),
        Request::WirePulse { us } => Op::Pulse(us),
        Request::WireTrain { gap_us, breaks, .. } => Op::Train {
            gap_us,
            breaks,
            announce: tail,
        },
        Request::WireBaud { bps } => Op::Baud(bps),
        Request::EdgeDrain { max } => Op::Drain(max),
        Request::CaptureReset => Op::Reset,
        Request::AdapterPanic => Op::Panic,
        _ => return Err(ErrorCode::UnknownKind),
    })
}

/// Serve one instrument request: returns the length of the answer built in
/// `out`, 0 when it started a wire op, whose DONE the server owes at
/// `WireDone`.
pub(super) fn handle<P: InstrumentProviders>(
    op: Op,
    kind: u8,
    seq: u16,
    bus: &mut BusController<P>,
    out: &mut [u8],
) -> usize {
    let res = match op {
        Op::Drain(max) => {
            let max = (max as usize).min(DRAIN_MAX);
            let mut falls = [0u16; DRAIN_MAX];
            let mut rises = [0u16; DRAIN_MAX];
            let mut capture = bus.edges();
            // Rises snapshot FIRST: an edge pair landing between the two
            // ring reads then tears as fall-now/rise-later, and the client
            // defers the surplus falls until their rises drain (the wire
            // idles high, falls lead). Falls-first would tear the other
            // way - a rise shipped a batch ahead of its fall.
            let nr = capture.drain_rises(&mut rises[..max]);
            let nf = capture.drain_falls(&mut falls[..max]);
            let mut edges = EdgeLists::default();
            edges.overflow = capture.overflow();
            edges.now = bus.now();
            edges.falls = &falls[..nf];
            edges.rises = &rises[..nr];
            return built(response::done(out, seq, kind, &edges));
        }
        Op::Reset => {
            bus.edges().reset();
            return built(response::done(out, seq, kind, &()));
        }
        Op::Panic => {
            // The compiler cannot see the zero, so the division stays and
            // panics through core's division-by-zero function. That function
            // keeps a frame pointer for a panic handler to walk, where a
            // `panic!` here would call the panic entry from this code, which
            // keeps none.
            let zero = core::hint::black_box(0);
            return 1 / zero;
        }
        Op::Send(bytes) => bus.wire_send(bytes),
        Op::Burst(stream) => bus.wire_burst(stream),
        Op::Pulse(us) => bus.wire_pulse_low(us),
        Op::Train {
            gap_us,
            breaks,
            announce,
        } => bus.wire_train(announce, gap_us, breaks),
        Op::Baud(bps) => bus.wire_baud(bps),
    };
    let code = match res {
        Ok(()) => return 0,
        Err(SubmitError::Busy) => ErrorCode::Busy,
        // Every rate WIRE_BAUD refuses, the floor included, is BAD_RATE.
        Err(SubmitError::Invalid(_)) if kind == kind::WIRE_BAUD => ErrorCode::BadRate,
        Err(SubmitError::Invalid(InvalidReason::TooLong | InvalidReason::BadSpan)) => {
            ErrorCode::TooLong
        }
        Err(SubmitError::Invalid(InvalidReason::BadRate)) => ErrorCode::BadRate,
        Err(_) => ErrorCode::Malformed,
    };
    built(response::error(out, seq, kind, code))
}

/// The DONE of a wire op the engine finished at `tick`.
pub(super) fn released(out: &mut [u8], seq: u16, kind: u8, tick: u32) -> usize {
    if kind == kind::WIRE_BAUD {
        return built(response::done(out, seq, kind, &()));
    }
    let mut r = Released::default();
    r.tick = tick;
    built(response::done(out, seq, kind, &r))
}

#[cfg(test)]
mod tests {
    use std::vec;
    use std::vec::Vec;

    use osc_adapter_protocol::code::ErrorCode;
    use osc_adapter_protocol::envelope::{HEADER, KIND_NONE, SEQ_NONE};
    use osc_adapter_protocol::kind::*;

    use osc_bus_controller::engine::Span;

    use crate::records::{MAX_RESPONSE, REQUEST_BUFFER_LEN};
    use crate::server::{DRAIN_MAX, WIRE_BURST_STREAM_MAX};
    use crate::testutil::server::{Resp, ping, req, rig};
    use osc_bus_controller::testutil::WireOp;

    fn error(seq: u16, kind: u8, code: ErrorCode) -> Resp {
        Resp::Error { seq, kind, code }
    }

    fn tick_done(seq: u16, kind: u8, tick: u32) -> Resp {
        Resp::Done {
            seq,
            kind,
            result: tick.to_le_bytes().to_vec(),
        }
    }

    #[test]
    fn wire_send_answers_the_release_tick_on_its_seq() {
        let mut r = rig();
        // Raw bytes DE AD: no shape check applies.
        r.send(&req(WIRE_SEND, 0x0BB8, &[0xDE, 0xAD]));
        assert!(r.take().is_empty(), "accepted: no reply until TC");
        assert_eq!(
            r.wire.log(),
            vec![WireOp::Claim, WireOp::Break, WireOp::Send(vec![0xDE, 0xAD])]
        );

        r.clock.advance(55);
        r.bus.on_tx_complete();
        r.pump();
        assert_eq!(r.take(), [tick_done(0x0BB8, WIRE_SEND, 55)]);

        // Retired: the next wire op is accepted.
        r.send(&req(WIRE_PULSE, 2, &[100, 0]));
        assert!(r.take().is_empty(), "no ERROR");
        r.clock.advance(100);
        r.pump();
        assert_eq!(r.take(), [tick_done(2, WIRE_PULSE, 155)]);
    }

    #[test]
    fn wire_ops_and_exchanges_answer_each_other_busy() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.send(&req(WIRE_SEND, 2, &[0x55]));
        assert_eq!(r.take(), [error(2, WIRE_SEND, ErrorCode::Busy)]);

        let mut r = rig();
        r.send(&req(WIRE_SEND, 2, &[0x55]));
        r.send(&ping(1, 5));
        r.send(&req(WIRE_BAUD, 3, &[0, 0]));
        assert_eq!(
            r.take(),
            [
                error(1, OSC_EXCHANGE, ErrorCode::Busy),
                error(3, WIRE_BAUD, ErrorCode::Malformed)
            ],
            "an unparsable body answers MALFORMED ahead of BUSY"
        );
    }

    #[test]
    #[should_panic(expected = "attempt to divide by zero")]
    fn adapter_panic_panics_while_the_bus_is_busy() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.send(&req(ADAPTER_PANIC, 2, &[]));
    }

    #[test]
    fn adapter_panic_with_a_body_is_malformed() {
        let mut r = rig();
        r.send(&req(ADAPTER_PANIC, 2, &[0]));
        assert_eq!(r.take(), [error(2, ADAPTER_PANIC, ErrorCode::Malformed)]);
    }

    #[test]
    fn edge_capture_answers_while_the_bus_is_busy() {
        let mut r = rig();
        r.send(&ping(1, 5));
        r.send(&req(EDGE_DRAIN, 2, &[64]));
        r.send(&req(CAPTURE_RESET, 3, &[]));
        let got = r.take();
        assert!(
            matches!(
                got[..],
                [
                    Resp::Done {
                        seq: 2,
                        kind: EDGE_DRAIN,
                        ..
                    },
                    Resp::Done {
                        seq: 3,
                        kind: CAPTURE_RESET,
                        ..
                    }
                ]
            ),
            "{got:?}"
        );
    }

    #[test]
    fn malformed_wire_ops_answer_on_their_seq() {
        let cases: [(u8, &[u8]); 9] = [
            // Empty send: a bare break never raises TC.
            (WIRE_SEND, &[]),
            // A burst stream with a truncated frame.
            (WIRE_BURST, &[5, 0xAA]),
            (WIRE_PULSE, &[10]),
            (WIRE_PULSE, &[0, 0]),
            // No announce byte.
            (WIRE_TRAIN, &[0x90, 0x01, 4]),
            (WIRE_TRAIN, &[0x90]),
            (WIRE_BAUD, &[1, 2]),
            (EDGE_DRAIN, &[]),
            (CAPTURE_RESET, &[0]),
        ];
        for (kind, body) in cases {
            let mut r = rig();
            r.send(&req(kind, 9, body));
            assert_eq!(
                r.take(),
                [error(9, kind, ErrorCode::Malformed)],
                "kind {kind:#04x} body {body:?}"
            );
            assert!(r.wire.log().is_empty(), "nothing reached the wire");
        }
    }

    fn burst_request(frame_len: usize, frames: usize) -> Vec<u8> {
        let mut body = Vec::new();
        for _ in 0..frames {
            body.push(frame_len as u8);
            body.extend(std::iter::repeat_n(0xAA, frame_len));
        }
        req(WIRE_BURST, 1, &body)
    }

    #[test]
    fn wire_burst_takes_a_full_request_and_no_more() {
        assert_eq!(WIRE_BURST_STREAM_MAX, 507);
        let mut r = rig();
        r.send(&burst_request(168, 3));
        assert!(r.take().is_empty(), "accepted: no reply until TC");
        assert_eq!(r.wire.log()[2], WireOp::Send(vec![0xAA; 168]));

        let mut r = rig();
        r.send(&burst_request(126, 4));
        assert_eq!(r.take(), [error(SEQ_NONE, KIND_NONE, ErrorCode::Framing)]);
        assert!(r.wire.log().is_empty(), "nothing reached the wire");
    }

    #[test]
    fn a_burst_is_read_in_place_frame_by_frame() {
        let mut r = rig();
        let mut body = Vec::new();
        for (i, len) in [3usize, 1, 200, 7].into_iter().enumerate() {
            body.push(len as u8);
            body.extend((0..len).map(|j| (i * 50 + j) as u8));
        }
        let request = req(WIRE_BURST, 9, &body);
        r.send(&request);
        // Each frame is sent from the request's own bytes: the fake wire
        // checks them unchanged until its TC.
        let mut at = HEADER;
        for _ in 0..4 {
            let len = request[at] as usize;
            assert_eq!(r.store.in_flight(), Some(at + 1..at + 1 + len));
            at += 1 + len;
            r.wire.complete();
            r.bus.on_tx_complete();
        }
        r.pump();
        assert!(matches!(r.take()[..], [Resp::Done { seq: 9, .. }]));
        let sent: Vec<Vec<u8>> = r
            .wire
            .log()
            .into_iter()
            .filter_map(|op| match op {
                WireOp::Send(b) => Some(b),
                _ => None,
            })
            .collect();
        assert_eq!(sent.concat().len(), body.len() - 4);
    }

    fn edges(r: &Resp) -> (u8, u32, Vec<u16>, Vec<u16>) {
        let Resp::Done {
            kind: EDGE_DRAIN,
            result: e,
            ..
        } = r
        else {
            panic!("EDGE_DRAIN DONE, got {r:?}");
        };
        let (fall_n, rise_n) = (e[5] as usize, e[6] as usize);
        assert_eq!(e.len(), 7 + 2 * (fall_n + rise_n));
        let t = |i: usize| u16::from_le_bytes([e[7 + 2 * i], e[8 + 2 * i]]);
        (
            e[0],
            u32::from_le_bytes([e[1], e[2], e[3], e[4]]),
            (0..fall_n).map(t).collect(),
            (fall_n..fall_n + rise_n).map(t).collect(),
        )
    }

    #[test]
    fn edge_drain_ships_staged_captures_and_the_drain_anchor() {
        let mut r = rig();
        r.bus.edges().stage(&[100, 300, 65500], &[110, 310]);
        r.clock.advance(0x0001_0032);
        r.send(&req(EDGE_DRAIN, 5, &[64]));
        let got = r.take();
        let (flags, now, falls, rises) = edges(&got[0]);
        assert_eq!(flags, 0, "no overflow");
        assert_eq!(now, 0x0001_0032, "now = the anchor floor");
        assert_eq!(falls, [100, 300, 65500]);
        assert_eq!(rises, [110, 310]);

        // Drained: a second drain answers empty.
        r.send(&req(EDGE_DRAIN, 6, &[64]));
        let (_, _, falls, rises) = edges(&r.take()[0]);
        assert!(falls.is_empty() && rises.is_empty());
    }

    #[test]
    fn edge_drain_clamps_and_reports_sticky_overflow() {
        let mut r = rig();
        let many: Vec<u16> = (0..100).collect();
        r.bus.edges().stage(&many, &[]);
        r.bus.edges().set_overflow();
        r.send(&req(EDGE_DRAIN, 1, &[255]));
        let (flags, _, falls, _) = edges(&r.take()[0]);
        assert_eq!(falls.len(), DRAIN_MAX, "clamped per ring");
        assert_eq!(flags, 1, "overflow flagged");

        // Reset clears captures + the flag.
        r.send(&req(CAPTURE_RESET, 2, &[]));
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 2,
                kind: CAPTURE_RESET,
                result: vec![]
            }]
        );
        assert_eq!(r.bus.edges().resets(), 1);
        r.send(&req(EDGE_DRAIN, 3, &[64]));
        let (flags, _, falls, rises) = edges(&r.take()[0]);
        assert_eq!((flags, falls.len(), rises.len()), (0, 0, 0));
    }

    #[test]
    fn wire_train_dispatches_gap_breaks_and_announce() {
        let mut r = rig();
        // Gap 400 us, 4 breaks, announce FE 05 70.
        r.send(&req(WIRE_TRAIN, 7, &[0x90, 0x01, 4, 0xFE, 0x05, 0x70]));
        assert!(
            r.take().is_empty(),
            "accepted: no reply until the train ends"
        );
        assert_eq!(
            r.wire.log(),
            vec![
                WireOp::Claim,
                WireOp::Break,
                WireOp::Send(vec![0xFE, 0x05, 0x70])
            ]
        );
        r.bus.on_tx_complete();
        for _ in 0..4 {
            r.bus.on_deadline();
        }
        r.pump();
        assert_eq!(r.take(), [tick_done(7, WIRE_TRAIN, 0)]);
    }

    #[test]
    fn wire_baud_dispatches_raw_bps_and_answers_empty() {
        let mut r = rig();
        r.send(&req(WIRE_BAUD, 9, &[0xAF, 0x26, 0x0F, 0x00]));
        r.pump();
        assert_eq!(
            r.take(),
            [Resp::Done {
                seq: 9,
                kind: WIRE_BAUD,
                result: vec![]
            }]
        );
        assert_eq!(r.baud.applied_raw(), vec![0x000F_26AF]);
    }

    #[test]
    fn a_wire_span_past_the_store_answers_too_long() {
        let mut r = rig();
        let past = Span {
            at: REQUEST_BUFFER_LEN - 1,
            len: 4,
        };
        let mut out = [0; MAX_RESPONSE];
        let n = super::handle(super::Op::Send(past), WIRE_SEND, 7, &mut r.bus, &mut out);
        assert_eq!(
            Resp::parse(&out[..n]),
            error(7, WIRE_SEND, ErrorCode::TooLong)
        );
        assert!(r.wire.log().is_empty(), "nothing reached the wire");
    }

    #[test]
    fn wire_baud_below_the_floor_is_a_bad_rate() {
        let mut r = rig();
        r.send(&req(WIRE_BAUD, 9, &9_599u32.to_le_bytes()));
        r.send(&req(WIRE_BAUD, 10, &0u32.to_le_bytes()));
        assert_eq!(
            r.take(),
            [
                error(9, WIRE_BAUD, ErrorCode::BadRate),
                error(10, WIRE_BAUD, ErrorCode::BadRate)
            ]
        );
        assert!(r.baud.applied_raw().is_empty(), "the rate in force stays");
    }

    #[test]
    fn wire_baud_to_a_rate_the_adapter_cannot_produce_is_a_bad_rate() {
        let mut r = rig();
        r.baud.refuse_raw();
        r.send(&req(WIRE_BAUD, 9, &115_200u32.to_le_bytes()));
        assert_eq!(r.take(), [error(9, WIRE_BAUD, ErrorCode::BadRate)]);
    }
}
