#![doc = include_str!("../README.md")]
// The crate does no I/O of its own, does not allocate and has no statics, so
// a program can hold more than one instance.
//
// The modules depend on each other in one direction. The private `records`
// leaf holds the sizes of the records and of the request buffer, and the
// record sink. The pipe uses it and `traits` only. The protocol server uses it
// and the engine.
//
// The provider traits in `traits` belong to this crate, which is their
// consumer. The engine's own provider traits are in
// `osc_bus_controller::traits`.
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
