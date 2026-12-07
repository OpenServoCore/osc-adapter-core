//! osc-adapter-core: the chip-independent part of an OSC USB adapter.
//!
//! Grid position ([driver-pattern sec 2.6](
//! https://github.com/OpenServoCore/osc-servo-drivers/blob/main/docs/driver-pattern.md)):
//! core-lib row, bus controller column.
//! Depends on the foundation row and on the bus engine of
//! `osc-bus-controller` only; sans-io, alloc-free, no statics -
//! multi-instance by construction. The protocol server turns the requests and
//! records of `osc-adapter-protocol` into engine commands and back. The pipe is
//! the USB device that carries those records, and the LED shows the pipe's
//! activity.
//!
//! The modules depend on each other in one direction. A private leaf
//! module holds the sizes of the records and of the request buffer, and
//! the record sink. The pipe uses it and [`traits`] only. The protocol server
//! uses it and the engine.
//!
//! The provider traits in [`traits`] belong to this crate, their consumer
//! (driver-pattern sec 5.1). The engine's own provider traits are in
//! `osc_bus_controller::traits`.
#![no_std]
#![warn(missing_docs, missing_debug_implementations)]

#[cfg(test)]
extern crate std;

pub mod led;
pub mod pipe;
mod records;
pub mod server;
pub mod traits;

#[cfg(test)]
pub(crate) mod testutil;
