//! The IN queue. It holds the response records in the IN storage between the
//! protocol server and the bulk IN packets. The server builds each record in
//! room the queue reserves in the storage, and the controller sends each
//! packet straight from it.

use dma_buffers::queue::Queue;

use crate::records::{MAX_RESPONSE, RecordSink};

/// Bytes of IN storage the [`Endpoints`](crate::traits::Endpoints)
/// provider owns. A whole RX ring of statuses fits in it.
pub const IN_QUEUE_LEN: usize = 4096;

/// The alignment of every bulk IN packet's start in the IN storage. A
/// controller's [`PACKET_ALIGN`](crate::traits::Endpoints::PACKET_ALIGN)
/// divides it.
pub const IN_ALIGN: usize = 4;

/// The positions of the records in the IN storage. A record never splits
/// across the end of the storage, so every packet is one contiguous span.
pub(super) type InQueue = Queue<IN_QUEUE_LEN, IN_ALIGN>;

/// The IN queue as the protocol server's [`RecordSink`]. Each record goes in
/// room the queue reserves in the IN storage.
pub struct InSink<'a> {
    pub(super) queue: &'a mut InQueue,
}

impl core::fmt::Debug for InSink<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("InSink").finish_non_exhaustive()
    }
}

impl RecordSink for InSink<'_> {
    fn record(&mut self, build: impl FnOnce(&mut [u8]) -> usize) -> bool {
        let Ok(mut room) = self.queue.reserve(MAX_RESPONSE) else {
            return false;
        };
        let n = build(&mut room);
        room.commit(n);
        true
    }
}

/// Every burst ends in a short packet (adapter-protocol sec 11). A host read
/// completes only on a short packet. Thus a burst that ends on a full packet
/// stays unread until the next record arrives, unless a zero-length packet
/// follows.
pub(super) fn owes_zlp(sent: usize, mps: usize, drained: bool) -> bool {
    sent == mps && drained
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_burst_ending_on_a_full_packet_owes_a_zlp() {
        for mps in [64, 512] {
            assert!(owes_zlp(mps, mps, true));
            assert!(!owes_zlp(mps, mps, false), "the burst goes on");
            assert!(!owes_zlp(mps - 1, mps, true), "already short");
            assert!(!owes_zlp(0, mps, true), "the zlp itself");
        }
    }
}
