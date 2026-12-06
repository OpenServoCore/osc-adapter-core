//! The link layer: the chip-agnostic server that bridges pipe records
//! (`osc_adapter_link::record`) to the engine, and the adapter's own size
//! limits, which INFO reports (link sec 4.1).
//! Depends on `engine`; the engine never depends on this.

use osc_adapter_link::record::{self, HEADER};

use osc_bus_controller::engine::MAX_TB_PAYLOAD;

pub mod server;
#[cfg_attr(not(feature = "bench"), path = "wire_stub.rs")]
mod wire;

pub use crate::records::{MAX_REQUEST, MAX_RESPONSE, RecordSink};
pub use osc_bus_controller::traits::DRAIN_MAX;
pub use server::{AdapterRequest, LinkServer, Rails};
// A tinyboot FRAME at the largest data fits a response.
const _: () = assert!(HEADER + 1 + 6 + MAX_TB_PAYLOAD <= MAX_RESPONSE);
/// Largest WIRE_BURST frame train: a whole request less its header.
pub const WIRE_BURST_STREAM_MAX: usize = MAX_REQUEST - HEADER;

/// Returns the length of a record built in a sink's room, or 0, which
/// queues nothing, for a record that did not fit. Every record fits in
/// [`MAX_RESPONSE`] bytes, so the 0 does not occur.
fn built(record: Result<&[u8], record::Error>) -> usize {
    record.map_or(0, <[u8]>::len)
}
