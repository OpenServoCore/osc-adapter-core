//! `wire` without the `bench` feature: the server never advertises
//! INSTRUMENT, so it answers UNSUPPORTED before reaching here.

use osc_adapter_link::record;

use osc_bus_controller::engine::{BusController, Span};
use osc_bus_controller::traits::Providers;

use super::built;

pub(super) fn handle<P: Providers>(
    kind: u8,
    seq: u16,
    _body: Span,
    _bus: &mut BusController<P>,
    out: &mut [u8],
) -> usize {
    built(record::error(out, seq, kind, record::ERR_UNSUPPORTED))
}
