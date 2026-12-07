//! `wire` without the `instrument` feature: the server never advertises
//! INSTRUMENT, so it answers UNSUPPORTED before reaching here.

use osc_adapter_protocol::code::ErrorCode;
use osc_adapter_protocol::request::Request;

use osc_bus_controller::engine::Span;

pub(super) enum Op {}

pub(super) fn op(_: &Request<'_>, _: Span) -> Result<Op, ErrorCode> {
    Err(ErrorCode::Unsupported)
}

/// The engine emits no wire op's end without the feature.
pub(super) fn released(_out: &mut [u8], _seq: u16, _kind: u8, _tick: u32) -> usize {
    0
}
