//! The sizes of the protocol records and of the request buffer, and the
//! record sink that responses are built in. The pipe and the protocol server
//! share them.

/// Largest request the adapter accepts, `len` included. It is well past the
/// size of an OSC_EXCHANGE with a 252-byte payload.
pub const MAX_REQUEST: usize = 512;
/// Largest response the adapter sends, `len` included. A FRAME that carries
/// a full osc status fits in it, and so does an edge drain at its cap.
pub const MAX_RESPONSE: usize = 300;
/// Bytes of request buffer the [`Endpoints`](crate::traits::Endpoints)
/// provider owns. The request buffer is also the bus engine's frame store.
/// A port binds its
/// [`FrameStore`](osc_bus_controller::traits::FrameStore) to the same
/// memory, with
/// [`FrameStore::LEN`](osc_bus_controller::traits::FrameStore::LEN) equal
/// to this. A port with another length does not build.
pub const REQUEST_BUFFER_LEN: usize = 2048;

/// Where outbound records go (the USB IN queue, a test log, a simulated
/// pipe). The server asks for room before it takes a request or an engine
/// event and builds at most one record in it. A full sink holds the server
/// back, so no record is ever dropped.
pub trait RecordSink {
    /// Gives `build` room for one record, at least [`MAX_RESPONSE`] bytes,
    /// and queues as many of its first bytes as `build` returns. A return of
    /// 0 queues nothing. Returns false, without calling
    /// `build`, while the sink is full.
    fn record(&mut self, build: impl FnOnce(&mut [u8]) -> usize) -> bool;
}
