//! `wire` without the `instrument` feature: the server never advertises
//! INSTRUMENT, so it answers UNSUPPORTED before reaching here.

use osc_adapter_protocol::code::ErrorCode;
use osc_adapter_protocol::request::Request;

use osc_bus_controller::engine::{BusController, Span};
use osc_bus_controller::traits::Providers;

pub(super) enum Op {}

pub(super) fn op(_: &Request<'_>, _: Span) -> Result<Op, ErrorCode> {
    Err(ErrorCode::Unsupported)
}

pub(super) fn handle<P: Providers>(
    op: Op,
    _kind: u8,
    _seq: u16,
    _bus: &mut BusController<P>,
    _out: &mut [u8],
) -> usize {
    match op {}
}

/// The engine emits no wire op's end without the feature.
pub(super) fn released(_out: &mut [u8], _seq: u16, _kind: u8, _tick: u32) -> usize {
    0
}
