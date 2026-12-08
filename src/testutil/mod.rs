//! Recording fake endpoints and the protocol-server rig, over the engine's fake
//! providers from `osc_bus_controller::testutil`. A fake keeps its state
//! behind an `Rc`. The driver owns one clone, and the test reads another.

mod endpoints;
pub mod server;

pub use endpoints::{EpOp, FakeEndpoints};
