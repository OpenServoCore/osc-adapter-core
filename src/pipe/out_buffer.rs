//! The request buffer: the controller writes each bulk OUT packet into it,
//! the protocol server parses the requests where they were written, and the
//! bus sends a request's frame from the request's own bytes. A request that
//! a packet ends inside stays in place, and the next packet is written
//! right behind it, so the request is whole without a copy.

use core::ops::Range;

use crate::records::REQUEST_BUFFER_LEN;

const CAP: usize = REQUEST_BUFFER_LEN;

/// Bytes a frame may reach past the request it is sent from: its CRC, when
/// nothing follows the request.
const CRC_SLACK: usize = 2;

/// Where the requests stand in the request buffer. The bytes in use are
/// `parsed..tail` and the frame the bus still sends from. The endpoint
/// accepts a packet only once the server has taken every whole request, so
/// at that moment `parsed..tail` is the start of one request at most.
pub(super) struct OutBuffer {
    /// First byte the server has not taken.
    parsed: usize,
    /// End of the bytes received. The next packet is written here, and it is
    /// aligned whenever the endpoint may accept.
    tail: usize,
    /// The bytes the bus sends from, as the server last reported them. A
    /// frame is held only by a request the server took, so this only ever
    /// shrinks between reports.
    held: Option<Range<usize>>,
    state: State,
}

#[derive(Copy, Clone, PartialEq, Eq)]
enum State {
    /// The endpoint may accept a packet at `tail`.
    Accepting,
    /// A packet was written and the server has not yet taken every whole
    /// request behind `parsed`.
    Pending,
    /// The server has taken every whole request and no packet fits yet:
    /// the endpoint stays parked until the bus lets go of its frame.
    Waiting,
}

/// The start of a request moving in the request buffer: the bytes at `from`
/// go to `to`.
pub(super) struct Move {
    pub(super) from: Range<usize>,
    pub(super) to: usize,
}

fn overlaps(a: &Range<usize>, b: &Range<usize>) -> bool {
    a.start < b.end && b.start < a.end
}

impl OutBuffer {
    pub(super) const fn new() -> Self {
        Self {
            parsed: 0,
            tail: 0,
            held: None,
            state: State::Accepting,
        }
    }

    /// Forgets every request, and waits to accept until [`settle`]
    /// (Self::settle) finds room clear of the frame the bus may still send
    /// from.
    pub(super) fn restart(&mut self) {
        self.parsed = self.tail;
        self.state = State::Waiting;
    }

    /// Returns true while the server has something to do: requests to take,
    /// or a frame to let go of before the endpoint can accept.
    pub(super) fn busy(&self) -> bool {
        self.state != State::Accepting
    }

    /// Returns true while a packet waits for the server to take its
    /// requests.
    #[cfg(test)]
    pub(super) fn pending(&self) -> bool {
        self.state == State::Pending
    }

    /// The bytes the server has not taken.
    pub(super) fn unparsed(&self) -> Range<usize> {
        self.parsed..self.tail
    }

    /// The server took `n` bytes, and the bus sends from `held`.
    pub(super) fn take(&mut self, n: usize, held: Option<Range<usize>>) {
        debug_assert!(n <= self.tail - self.parsed);
        self.parsed += n;
        self.held = held;
    }

    pub(super) fn drained(&self) -> bool {
        self.parsed == self.tail
    }

    /// The start of room for one packet of `mps` bytes that holds no byte in
    /// use, if any, a multiple of `align`.
    fn room(&self, used: Range<usize>, mps: usize, align: usize) -> Option<usize> {
        let held = self.held.clone().unwrap_or(0..0);
        [used.end, held.end, 0]
            .into_iter()
            .map(|c| c.next_multiple_of(align))
            .find(|&c| {
                let room = c..c + mps;
                room.end <= CAP && !overlaps(&room, &used) && !overlaps(&room, &held)
            })
    }

    /// A packet of `len` bytes was written at `tail`. Returns where the
    /// parked endpoint points meanwhile: room for one packet of `mps` bytes
    /// that holds no byte in use, so a packet the endpoint refuses changes
    /// nothing even if the controller writes it.
    pub(super) fn on_packet(&mut self, len: usize, mps: usize, align: usize) -> usize {
        self.tail += len;
        self.state = State::Pending;
        let room = self.room(self.parsed..self.tail + CRC_SLACK, mps, align);
        // `settle` accepted the packet only with such room behind it.
        debug_assert!(room.is_some(), "no room to park in");
        room.unwrap_or(0)
    }

    /// Where the endpoint points while parked with nothing pending.
    pub(super) fn park_room(&self, mps: usize, align: usize) -> usize {
        self.room(self.parsed..self.tail + CRC_SLACK, mps, align)
            .unwrap_or(0)
    }

    /// Readies the buffer for the next packet once the server has taken
    /// every whole request, and returns where that packet is written, with
    /// the move the caller makes before the endpoint accepts. The start of a
    /// request left in the buffer ends aligned so the packet continues it,
    /// and moves to the base when less than a packet of room is left behind
    /// it. `None` while no room clear of the bus's frame takes a packet and
    /// then leaves room to park in behind it.
    pub(super) fn settle(&mut self, mps: usize, align: usize) -> Option<(usize, Option<Move>)> {
        let len = self.tail - self.parsed;
        if len == 0 && self.held.is_none() {
            self.parsed = 0;
            self.tail = 0;
            self.state = State::Accepting;
            return Some((0, None));
        }
        // With nothing left to take, the next packet goes right behind the
        // frame, whose CRC may reach past `tail`. Behind `tail` instead, the
        // writes would creep up the buffer by a packet each until none fits
        // before the end and the base is under the frame, so immediate
        // requests would wait for the bus (adapter-protocol sec 3).
        let mut end = self.tail;
        if len == 0
            && let Some(h) = &self.held
        {
            end = h.end;
        }
        let in_place = end.next_multiple_of(align);
        let at_base = len.next_multiple_of(align);
        let fits = |at: usize| {
            let start = at - len;
            let packet = start..at + mps;
            packet.end <= CAP
                && !self.held.as_ref().is_some_and(|h| overlaps(h, &packet))
                && self
                    .room(start..packet.end + CRC_SLACK, mps, align)
                    .is_some()
        };
        let at = [in_place, at_base].into_iter().find(|&at| fits(at));
        let Some(at) = at else {
            self.state = State::Waiting;
            return None;
        };
        let start = at - len;
        let moved = (len > 0 && start != self.parsed).then_some(Move {
            from: self.parsed..self.tail,
            to: start,
        });
        self.parsed = start;
        self.tail = at;
        self.state = State::Accepting;
        Some((at, moved))
    }
}

#[cfg(test)]
mod tests {
    use std::vec;

    use super::*;

    const ALIGN: usize = 4;

    /// [`OutBuffer::settle`] with its move made in `buf`.
    fn settle(b: &mut OutBuffer, buf: &mut [u8], mps: usize) -> Option<usize> {
        let (at, moved) = b.settle(mps, ALIGN)?;
        if let Some(m) = moved {
            buf.copy_within(m.from, m.to);
        }
        Some(at)
    }

    #[test]
    fn a_packet_that_ends_on_a_request_returns_to_the_base() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        assert_eq!(b.on_packet(37, 512, ALIGN), 40);
        b.take(37, None);
        assert_eq!(settle(&mut b, &mut buf, 512), Some(0));
    }

    #[test]
    fn a_full_packet_continues_a_request_in_place() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        b.on_packet(64, 64, ALIGN);
        b.take(50, None);
        assert_eq!(settle(&mut b, &mut buf, 64), Some(64), "no byte moved");
        assert_eq!(b.unparsed(), 50..64);
    }

    #[test]
    fn a_short_packet_moves_the_request_start_up_to_a_word() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        buf[..7].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7]);
        b.on_packet(7, 512, ALIGN);
        b.take(2, None);
        assert_eq!(settle(&mut b, &mut buf, 512), Some(8));
        assert_eq!(b.unparsed(), 3..8);
        assert_eq!(buf[3..8], [3, 4, 5, 6, 7]);
    }

    /// Fills the buffer with packets that each end inside a request, up to
    /// the last packet of room.
    fn near_the_end(b: &mut OutBuffer, buf: &mut [u8], mps: usize) {
        for _ in 0..CAP / mps - 1 {
            b.on_packet(mps, mps, ALIGN);
            b.take(mps - 1, None);
            settle(b, buf, mps);
            b.take(1, None);
        }
    }

    #[test]
    fn a_request_start_with_no_packet_of_room_behind_it_moves_to_the_base() {
        for mps in [64, 512] {
            let mut b = OutBuffer::new();
            let mut buf = vec![0; CAP];
            near_the_end(&mut b, &mut buf, mps);
            assert_eq!(b.tail, CAP - mps);
            assert_eq!(b.on_packet(mps, mps, ALIGN), 0, "parked at the base");
            b.take(mps - 5, None);
            buf[CAP - 5..].copy_from_slice(&[9, 8, 7, 6, 5]);
            assert_eq!(settle(&mut b, &mut buf, mps), Some(8));
            assert_eq!(buf[3..8], [9, 8, 7, 6, 5], "mps {mps}");
        }
    }

    #[test]
    fn the_crc_of_the_last_request_stays_clear_of_the_next_packet() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        b.on_packet(20, 512, ALIGN);
        b.take(20, Some(5..22));
        assert_eq!(settle(&mut b, &mut buf, 512), Some(24));
    }

    #[test]
    fn out_waits_while_the_held_frame_blocks_every_room() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        near_the_end(&mut b, &mut buf, 512);
        b.on_packet(512, 512, ALIGN);
        // A frame of the base's requests still on the wire.
        b.take(512 - 5, Some(0..300));
        assert_eq!(settle(&mut b, &mut buf, 512), None);
        assert!(b.busy());
        b.take(0, None);
        assert_eq!(settle(&mut b, &mut buf, 512), Some(8), "released");
    }
}
