//! Recording fake endpoints and the protocol-server rig, over the engine's fake
//! providers from `osc_bus_controller::testutil` (the drivers-crate mock
//! spirit: cloneable `Rc` state companions, one clone moved into the
//! driver).

mod endpoints;
pub mod server;

pub use endpoints::{EpOp, FakeEndpoints};
