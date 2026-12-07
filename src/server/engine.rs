//! The conversions between the protocol's types and the bus engine's: a
//! parsed request to the order the server acts on, a terminal to the
//! exchange result, an engine refusal to an ERROR code.

use osc_adapter_protocol::bus::TB_RATES;
use osc_adapter_protocol::code::{BusMode, ErrorCode, Expect, Features, Outcome};
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::result::Exchange;

use osc_bus_controller::command::{Outcome as EngineOutcome, TbExpect};
use osc_bus_controller::engine::{self, InvalidReason, Span, Terminal, window_fits};
use osc_bus_controller::traits::Deadline;
use osc_protocol::wire::{Id, Inst};
use osc_servo_abi::baud::BaudRate;

use super::wire;

/// A request as the server acts on it. It holds no borrow of the frame
/// store: a payload is named by where it is there.
pub(super) enum Order {
    Info,
    Rails { state: u8, mask: u8 },
    AdapterIap,
    SetBus { mode: BusMode, bps: u32 },
    Engine(engine::Request),
    Wire(wire::Op),
}

/// The order of a parsed request whose variable end is at `tail` in the
/// frame store. `Err` carries the ERROR code of a body the engine's limits
/// or the adapter's features refuse.
pub(super) fn to_engine<D: Deadline>(
    r: &Request<'_>,
    tail: Span,
    features: u16,
) -> Result<Order, ErrorCode> {
    Ok(match *r {
        Request::GetInfo => Order::Info,
        Request::Rails { state, mask } => Order::Rails { state, mask },
        Request::AdapterIap => Order::AdapterIap,
        Request::SetBus { mode, bps } => match mode {
            BusMode::Osc => Order::SetBus { mode, bps },
            BusMode::Tinyboot if features & Features::TINYBOOT != 0 => Order::SetBus { mode, bps },
            _ => return Err(ErrorCode::Unsupported),
        },
        Request::OscExchange { id, inst, .. } => Order::Engine(engine::Request::Exchange {
            id: Id::new(id),
            inst: Inst::from_byte(inst),
            payload: tail,
            stream_window_us: None,
        }),
        Request::OscStream {
            window_us,
            id,
            inst,
            ..
        } => {
            if !window_fits::<D>(window_us) {
                return Err(ErrorCode::Malformed);
            }
            Order::Engine(engine::Request::Exchange {
                id: Id::new(id),
                inst: Inst::from_byte(inst),
                payload: tail,
                stream_window_us: Some(window_us),
            })
        }
        Request::OscRescue => Order::Engine(engine::Request::Rescue),
        Request::OscDeadline { us } => Order::Engine(engine::Request::SetResponseDeadline { us }),
        Request::TbExchange {
            expect,
            cmd,
            addr,
            flags,
            ..
        } => {
            let window_us = expect.window_us();
            let expect = match expect {
                Expect::None => TbExpect::None,
                Expect::One { .. } => TbExpect::One,
                Expect::Collect { .. } => TbExpect::Collect,
                _ => return Err(ErrorCode::Malformed),
            };
            if !window_fits::<D>(window_us) {
                return Err(ErrorCode::Malformed);
            }
            Order::Engine(engine::Request::TbExchange {
                cmd,
                addr,
                flags,
                data: tail,
                expect,
                window_us,
            })
        }
        ref other => Order::Wire(wire::op(other, tail)?),
    })
}

/// The engine's rate change for SET_BUS, `Err(BadRate)` for a rate the mode
/// does not define (adapter-protocol sec 6).
pub(super) fn bus_baud(mode: BusMode, bps: u32) -> Result<engine::Request, ErrorCode> {
    let defined = match mode {
        BusMode::Osc => BaudRate::from_hz(bps).is_some(),
        _ => TB_RATES.contains(&bps),
    };
    if defined {
        Ok(engine::Request::BusBaud { bps })
    } else {
        Err(ErrorCode::BadRate)
    }
}

/// The exchange result (adapter-protocol sec 7) a terminal reports.
pub(super) fn exchange_of(t: &Terminal) -> Exchange {
    let mut x = Exchange::default();
    x.outcome = match t.outcome {
        EngineOutcome::Sent => Outcome::Sent,
        EngineOutcome::Complete => Outcome::Complete,
        EngineOutcome::Timeout { slot } => Outcome::Timeout { slot },
        // An engine outcome that no protocol byte names yet.
        _ => Outcome::Other(u8::MAX),
    };
    x.tick = t.tick;
    x.frames = t.evidence.statuses;
    x.garble = t.evidence.garble;
    x.trailing = t.evidence.garble_after_last_frame;
    x.laps = t.evidence.laps;
    x
}

pub(super) fn invalid_code(r: InvalidReason) -> ErrorCode {
    match r {
        InvalidReason::BadId => ErrorCode::BadId,
        InvalidReason::BadInst => ErrorCode::BadInst,
        InvalidReason::BadPayload => ErrorCode::BadPayload,
        InvalidReason::TooLong | InvalidReason::BadSpan => ErrorCode::TooLong,
        InvalidReason::BadRate => ErrorCode::BadRate,
        _ => ErrorCode::Malformed,
    }
}
