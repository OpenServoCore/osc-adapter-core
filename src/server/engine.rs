//! The conversions between the protocol's types and the bus engine's: a
//! parsed request to the order the server acts on, a terminal to the
//! exchange result, an engine refusal to an ERROR code; and the move of a
//! payload that makes room for its frame's CRC.

use osc_adapter_protocol::bus::{OSC_RATES, TB_RATES};
use osc_adapter_protocol::code::{BusMode, ErrorCode, Expect, Features, Outcome};
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::result::Exchange;

use osc_bus_controller::command::{Outcome as EngineOutcome, TbExpect};
use osc_bus_controller::engine::{
    BusController, DEFAULT_FLASH_STALL_US, InvalidReason, Span, StagedCommand, SubmitError,
    Terminal, window_fits,
};
use osc_bus_controller::traits::{Deadline, Providers};
use osc_protocol::wire::{Id, Inst};

use super::{Active, wire};

/// A request as the server acts on it. It holds no borrow of the frame
/// store: a payload is named by where it is there.
pub(super) enum Order {
    Info,
    Rails { state: u8, mask: u8 },
    AdapterIap,
    SetBus { mode: BusMode, bps: u32 },
    Engine(StagedCommand),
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
        Request::OscExchange { id, inst, .. } => Order::Engine(StagedCommand::Exchange {
            id: Id::new(id),
            inst: Inst::from_byte(inst),
            payload: tail,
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
            Order::Engine(StagedCommand::ExchangeStream {
                id: Id::new(id),
                inst: Inst::from_byte(inst),
                payload: tail,
                window_us,
            })
        }
        Request::OscRescue => Order::Engine(StagedCommand::Rescue),
        Request::OscDeadline { us } => Order::Engine(StagedCommand::SetResponseDeadline {
            us,
            flash_stall_us: DEFAULT_FLASH_STALL_US,
        }),
        Request::TbExchange {
            expect,
            cmd,
            addr,
            flags,
            ..
        } => {
            if !window_fits::<D>(expect.window_us()) {
                return Err(ErrorCode::Malformed);
            }
            let expect = match expect {
                Expect::None => TbExpect::None,
                Expect::One { window_us } => TbExpect::One { window_us },
                Expect::Collect { window_us } => TbExpect::Collect { window_us },
                _ => return Err(ErrorCode::Malformed),
            };
            Order::Engine(StagedCommand::TbExchange {
                cmd,
                addr,
                flags,
                data: tail,
                expect,
            })
        }
        ref other => Order::Wire(wire::op(other, tail)?),
    })
}

/// Moves a payload down 2 bytes inside its own request, so the frame's CRC
/// lands on the request's last two bytes and not on the request behind it.
pub(super) fn make_room<P: Providers>(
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

/// The engine's rate change for SET_BUS, `Err(BadRate)` for a rate the mode
/// does not define (adapter-protocol sec 6).
pub(super) fn bus_baud(mode: BusMode, bps: u32) -> Result<StagedCommand, ErrorCode> {
    let defined = match mode {
        BusMode::Osc => OSC_RATES.contains(&bps),
        _ => TB_RATES.contains(&bps),
    };
    if defined {
        Ok(StagedCommand::BusBaud { bps })
    } else {
        Err(ErrorCode::BadRate)
    }
}

/// The exchange result (adapter-protocol sec 7) a terminal of the request
/// `a` reports: `frames` counts the FRAMEs sent, and outside a chain the
/// missing reply's slot follows them.
pub(super) fn exchange_of(t: &Terminal, a: &Active) -> Exchange {
    let mut x = Exchange::default();
    x.outcome = match t.outcome {
        EngineOutcome::Sent => Outcome::Sent,
        EngineOutcome::Complete => Outcome::Complete,
        EngineOutcome::Timeout { slot } if a.chain => Outcome::Timeout { slot },
        EngineOutcome::Timeout { .. } => Outcome::Timeout { slot: a.next_slot },
        // An engine outcome the protocol cannot name fails the request:
        // adapter-protocol sec 4 forbids an outcome the client did not ask for.
        _ => {
            debug_assert!(false, "an engine outcome the protocol cannot name");
            Outcome::Timeout { slot: 0 }
        }
    };
    x.tick = t.tick;
    x.frames = t.evidence.statuses.saturating_sub(a.lost);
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
