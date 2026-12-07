//! Recording fake endpoints and the protocol-server rig, over the engine's fake
//! providers from `osc_bus_controller::testutil` (the drivers-crate mock
//! spirit: cloneable `Rc` state companions, one clone moved into the
//! driver).

use std::boxed::Box;
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::ops::Range;
use std::rc::Rc;
use std::vec::Vec;

use osc_adapter_protocol::envelope::HEADER;
use osc_adapter_protocol::usb::OPEN_SESSION;
use osc_bus_controller::testutil::{FakeStore, overlaps};

use crate::pipe::{IN_QUEUE_LEN, REQUEST_BUFFER_LEN};
use crate::server::MAX_REQUEST;
use crate::traits::{self, UsbEvent};

/// One call the pipe made on its endpoints.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EpOp {
    Finish(UsbEvent),
    SetAddress(u8),
    Ep0Reset,
    Ep0Send {
        bytes: Vec<u8>,
        data1: bool,
    },
    Ep0InNak,
    Ep0OutNak,
    Ep0ExpectStatus,
    Ep0Stall,
    OpenBulk(usize),
    CloseBulk,
    InSend {
        offset: usize,
        bytes: Vec<u8>,
        data1: bool,
    },
    InNak,
    InResetToggle,
    OutAccept {
        offset: usize,
    },
    OutPark {
        offset: usize,
        data1: bool,
    },
    OutResetToggle,
}

/// The IN storage, word-aligned as the controller's DMA requires.
#[repr(align(4))]
struct InStorage([u8; IN_QUEUE_LEN]);

/// The bulk OUT endpoint as the host sees it, and the host's own ledger of
/// the request stream it sent.
#[derive(Default)]
struct OutState {
    /// Where the controller writes the next packet.
    at: usize,
    /// The endpoint takes a packet.
    accepting: bool,
    /// The bytes of the requests the server may not have taken, as a span
    /// of the request buffer.
    in_use: Range<usize>,
    /// The start of the request the stream ends inside.
    partial: Vec<u8>,
    /// The stream broke its framing: the server ignores the rest.
    breached: bool,
}

impl OutState {
    /// Follows the stream past `bytes` the way the server frames it.
    fn extend(&mut self, bytes: &[u8]) {
        if self.breached {
            return;
        }
        self.partial.extend_from_slice(bytes);
        loop {
            let Some(len) = self.partial.get(..2) else {
                return;
            };
            let len = u16::from_le_bytes([len[0], len[1]]) as usize;
            if len < HEADER - 2 || 2 + len > MAX_REQUEST {
                self.breached = true;
                self.partial.clear();
                return;
            }
            if self.partial.len() < 2 + len {
                return;
            }
            self.partial.drain(..2 + len);
        }
    }

    fn new_session(&mut self) {
        self.partial.clear();
        self.breached = false;
        self.in_use = 0..0;
    }
}

struct EpState {
    events: RefCell<VecDeque<UsbEvent>>,
    log: RefCell<Vec<EpOp>>,
    high_speed: Cell<bool>,
    /// A host that takes every IN packet: each `in_send` queues its
    /// `InComplete`.
    host_reads: Cell<bool>,
    /// The address of the IN storage the pipe took, 0 before.
    in_base: Cell<usize>,
    /// The IN storage the pipe took, null before.
    in_storage: Cell<*mut InStorage>,
    store: FakeStore,
    out: RefCell<OutState>,
    /// The armed IN packet: its address, its bytes when armed and the
    /// toggle in the endpoint's register (DATA1 true).
    armed: RefCell<Option<(*const u8, Vec<u8>, bool)>>,
    /// Every IN packet the host took, as it read it at the IN's completion,
    /// and the toggle it came on.
    host_in: RefCell<Vec<(Vec<u8>, bool)>>,
    /// The toggle the OUT endpoint's register expects (DATA1 true).
    rx_expect: Cell<bool>,
    /// A refused packet is written at the parked address right before each
    /// accept: the retry in flight while the address moves.
    refuse_before_accept: Cell<bool>,
    /// Accepts whose parked room overlapped the request start right ahead
    /// of the new address.
    park_over_partial: Cell<usize>,
    /// A transfer flag set together with the flag of the event at the front
    /// of the queue.
    latched: Cell<Option<UsbEvent>>,
    /// The next transfer latches its flag with the event that follows.
    latch_next: Cell<bool>,
    /// The bulk pair is enabled: between `open_bulk` and `close_bulk`.
    bulk_open: Cell<bool>,
    /// The device address the controller answers on.
    address: Cell<u8>,
    /// The address of a SET_ADDRESS whose status stage is still to come.
    address_held: Cell<Option<u8>>,
}

impl Drop for EpState {
    fn drop(&mut self) {
        let storage = self.in_storage.get();
        if !storage.is_null() {
            // SAFETY: from `Box::into_raw` in `in_storage`, freed once, after
            // the pipe that holds it is gone with the last clone.
            drop(unsafe { Box::from_raw(storage) });
        }
    }
}

/// USB controller the test plays the host on: it queues the events, the
/// pipe's calls land in a log. `HS` is its
/// [`HIGH_SPEED_CAPABLE`](traits::Endpoints::HIGH_SPEED_CAPABLE).
#[derive(Clone)]
pub struct FakeEndpoints<const HS: bool = true>(Rc<EpState>);

impl<const HS: bool> FakeEndpoints<HS> {
    pub fn new(high_speed: bool) -> Self {
        FakeEndpoints(Rc::new(EpState {
            events: RefCell::new(VecDeque::new()),
            log: RefCell::new(Vec::new()),
            high_speed: Cell::new(high_speed),
            host_reads: Cell::new(false),
            in_base: Cell::new(0),
            in_storage: Cell::new(core::ptr::null_mut()),
            store: FakeStore::new(),
            out: RefCell::new(OutState::default()),
            armed: RefCell::new(None),
            host_in: RefCell::new(Vec::new()),
            rx_expect: Cell::new(false),
            refuse_before_accept: Cell::new(false),
            park_over_partial: Cell::new(0),
            latched: Cell::new(None),
            latch_next: Cell::new(false),
            bulk_open: Cell::new(false),
            address: Cell::new(0),
            address_held: Cell::new(None),
        }))
    }

    pub fn event(&self, event: UsbEvent) {
        if matches!(
            event,
            UsbEvent::InComplete { .. } | UsbEvent::OutComplete { .. }
        ) {
            assert!(
                self.0.latched.get().is_none(),
                "a transfer while a transfer flag is pending: the controller answers NAK"
            );
            if self.0.latch_next.take() {
                if event == (UsbEvent::InComplete { ep: 1 }) {
                    self.host_takes_armed();
                }
                self.0.latched.set(Some(event));
                return;
            }
        }
        let opens = match event {
            UsbEvent::BusReset => true,
            UsbEvent::Setup(p) => p[..2] == [0x41, OPEN_SESSION],
            _ => false,
        };
        if opens {
            self.0.out.borrow_mut().new_session();
        }
        self.0.events.borrow_mut().push_back(event);
    }

    /// The next transfer event sets its flag together with the event that
    /// follows it, as when the host completes a transfer and then sends a
    /// SETUP or resets the bus before the driver polls. A bus reset is
    /// served first. Otherwise the transfer is served first, and the SETUP
    /// on the next poll once [`finish`](traits::Endpoints::finish) cleared
    /// the transfer flag alone.
    pub fn latch_with_next_event(&self) {
        self.0.latch_next.set(true);
    }

    /// The host takes the armed IN packet, if any.
    fn host_takes_armed(&self) {
        if let Some((at, bytes, data1)) = self.0.armed.borrow_mut().take() {
            // SAFETY: the pipe armed these bytes of its IN storage, which
            // lives for the rest of the program, and writes them only after
            // the IN completes.
            let now = unsafe { core::slice::from_raw_parts(at, bytes.len()) };
            assert_eq!(now, &bytes[..], "the bytes of the packet in flight changed");
            self.0.host_in.borrow_mut().push((bytes, data1));
        }
    }

    fn mps(&self) -> usize {
        if self.0.high_speed.get() { 512 } else { 64 }
    }

    /// Writes `bytes` where the OUT endpoint points, as the controller
    /// does.
    fn write_out(&self, at: usize, bytes: &[u8]) {
        assert!(bytes.len() <= self.mps(), "a packet past the endpoint size");
        self.0.store.write(at, bytes);
    }

    /// The request buffer, which is also the engine's frame store.
    pub fn store(&self) -> &FakeStore {
        &self.0.store
    }

    /// The host sends `bytes` on the bulk OUT endpoint, which must accept.
    /// A packet on the wrong toggle (`toggle_ok` false) is a retry of one
    /// already taken: the controller writes it, and it is no new request.
    pub fn host_out(&self, bytes: &[u8], toggle_ok: bool) {
        let at = {
            let mut out = self.0.out.borrow_mut();
            assert!(out.accepting, "the host sends to an endpoint on NAK");
            if toggle_ok {
                out.accepting = false;
                out.in_use = out.at - out.partial.len()..out.at + bytes.len();
                out.extend(bytes);
            }
            out.at
        };
        self.write_out(at, bytes);
        self.event(UsbEvent::OutComplete {
            ep: 1,
            len: bytes.len(),
            toggle_ok,
        });
    }

    /// The host sends `bytes` on the toggle `data1`, and the endpoint's
    /// register decides whether it is a new packet or a retry. Returns true
    /// for a new packet.
    pub fn host_out_on(&self, bytes: &[u8], data1: bool) -> bool {
        let ok = data1 == self.0.rx_expect.get();
        self.host_out(bytes, ok);
        ok
    }

    /// The host sends `bytes` while the OUT endpoint answers NAK, and the
    /// controller writes them where the endpoint points all the same. No
    /// event follows.
    pub fn host_out_refused(&self, bytes: &[u8]) {
        let at = {
            let out = self.0.out.borrow();
            assert!(!out.accepting, "the endpoint would take the packet");
            out.at
        };
        self.write_out(at, bytes);
    }

    /// A refused packet of 0xFF is written where the parked endpoint points
    /// right before each accept, as when the controller writes the host's
    /// retry while the driver moves the address. Off by default.
    pub fn set_refuse_before_accept(&self, on: bool) {
        self.0.refuse_before_accept.set(on);
    }

    /// The accepts so far whose parked room overlapped the request start
    /// that sits right ahead of the new address.
    pub fn park_over_partial(&self) -> usize {
        self.0.park_over_partial.get()
    }

    /// The device address the controller answers on.
    pub fn address(&self) -> u8 {
        self.0.address.get()
    }

    /// Returns true while the bulk pair is enabled.
    pub fn bulk_open(&self) -> bool {
        self.0.bulk_open.get()
    }

    /// Returns true while the OUT endpoint takes a packet.
    pub fn out_accepting(&self) -> bool {
        self.0.out.borrow().accepting
    }

    /// An OUT address is aligned with a packet of room
    /// behind it inside the buffer, clear of the frame on the wire and of
    /// the bytes last reported held.
    fn check_out_offset(&self, offset: usize) {
        let align = <Self as traits::Endpoints>::PACKET_ALIGN;
        assert_eq!(offset % align, 0, "an OUT address off alignment: {offset}");
        let room = offset..offset + self.mps();
        assert!(
            room.end <= REQUEST_BUFFER_LEN,
            "no packet of room at {offset}"
        );
        self.0.store.check_clear(room, "OUT room");
    }

    pub fn set_host_reads(&self, on: bool) {
        self.0.host_reads.set(on);
    }

    pub fn log(&self) -> Vec<EpOp> {
        self.0.log.borrow().clone()
    }

    pub fn clear(&self) {
        self.0.log.borrow_mut().clear();
    }

    /// The bulk IN packets the host took, in order, as read when each IN
    /// completed.
    pub fn host_in(&self) -> Vec<Vec<u8>> {
        self.0
            .host_in
            .borrow()
            .iter()
            .map(|(b, _)| b.clone())
            .collect()
    }

    /// The toggle of each bulk IN packet the host took, in order.
    pub fn host_in_toggles(&self) -> Vec<bool> {
        self.0.host_in.borrow().iter().map(|&(_, t)| t).collect()
    }

    /// Returns true while an IN packet is armed.
    pub fn in_armed(&self) -> bool {
        self.0.armed.borrow().is_some()
    }

    /// The storage offset and length of each bulk IN packet armed since
    /// the last clear.
    pub fn in_spans(&self) -> Vec<(usize, usize)> {
        self.log()
            .into_iter()
            .filter_map(|op| match op {
                EpOp::InSend { offset, bytes, .. } => Some((offset, bytes.len())),
                _ => None,
            })
            .collect()
    }

    /// The bulk IN packets armed since the last clear.
    pub fn in_packets(&self) -> Vec<(Vec<u8>, bool)> {
        self.log()
            .into_iter()
            .filter_map(|op| match op {
                EpOp::InSend { bytes, data1, .. } => Some((bytes, data1)),
                _ => None,
            })
            .collect()
    }

    fn push(&self, op: EpOp) {
        self.0.log.borrow_mut().push(op);
    }
}

impl<const HS: bool> traits::Endpoints for FakeEndpoints<HS> {
    const HIGH_SPEED_CAPABLE: bool = HS;
    const PACKET_ALIGN: usize = 4;

    fn next_event(&mut self) -> Option<UsbEvent> {
        // A transfer flag set beside another is served first, unless the
        // other is a bus reset, and stays set until its own finish.
        let front = self.0.events.borrow().front().copied();
        if let Some(t) = self.0.latched.get()
            && front != Some(UsbEvent::BusReset)
        {
            let ep0 = matches!(
                t,
                UsbEvent::InComplete { ep: 0 } | UsbEvent::OutComplete { ep: 0, .. }
            );
            if !(ep0 && matches!(front, Some(UsbEvent::Setup(_)))) {
                return Some(t);
            }
            // An endpoint 0 transfer beside a SETUP is retired unserved, as
            // the provider does.
            self.0.latched.set(None);
        }
        let event = self.0.events.borrow_mut().pop_front();
        match event {
            Some(UsbEvent::InComplete { ep: 1 }) => self.host_takes_armed(),
            Some(UsbEvent::Setup(_)) => self.0.address_held.set(None),
            _ => {}
        }
        event
    }
    fn finish(&mut self, event: UsbEvent) {
        if self.0.latched.get() == Some(event) {
            self.0.latched.set(None);
        }
        // A controller that takes a new address at once, whose provider
        // holds it until the status stage.
        match event {
            UsbEvent::BusReset => {
                self.0.address_held.set(None);
                self.0.address.set(0);
            }
            UsbEvent::InComplete { ep: 0 } => {
                if let Some(addr) = self.0.address_held.take() {
                    self.0.address.set(addr);
                }
            }
            _ => {}
        }
        self.push(EpOp::Finish(event));
    }
    fn high_speed(&self) -> bool {
        self.0.high_speed.get()
    }
    fn set_address(&mut self, addr: u8) {
        self.0.address_held.set(Some(addr));
        self.push(EpOp::SetAddress(addr));
    }
    fn ep0_reset(&mut self) {
        self.push(EpOp::Ep0Reset);
    }
    fn ep0_send(&mut self, bytes: &[u8], data1: bool) {
        assert!(bytes.len() <= 64, "one endpoint 0 packet");
        self.push(EpOp::Ep0Send {
            bytes: bytes.to_vec(),
            data1,
        });
    }
    fn ep0_in_nak(&mut self) {
        self.push(EpOp::Ep0InNak);
    }
    fn ep0_out_nak(&mut self) {
        self.push(EpOp::Ep0OutNak);
    }
    fn ep0_expect_status(&mut self) {
        self.push(EpOp::Ep0ExpectStatus);
    }
    fn ep0_stall(&mut self) {
        self.push(EpOp::Ep0Stall);
    }
    fn open_bulk(&mut self, mps: usize) {
        self.0.armed.borrow_mut().take();
        let mut out = self.0.out.borrow_mut();
        out.new_session();
        out.accepting = false;
        drop(out);
        self.0.rx_expect.set(false);
        self.0.bulk_open.set(true);
        self.push(EpOp::OpenBulk(mps));
    }
    fn close_bulk(&mut self) {
        self.0.armed.borrow_mut().take();
        self.0.out.borrow_mut().accepting = false;
        self.0.bulk_open.set(false);
        self.push(EpOp::CloseBulk);
    }
    unsafe fn in_storage(&mut self) -> &'static mut [u8; IN_QUEUE_LEN] {
        assert_eq!(
            self.0.in_base.get(),
            0,
            "the pipe takes the IN storage once"
        );
        let storage = Box::into_raw(Box::new(InStorage([0; IN_QUEUE_LEN])));
        self.0.in_storage.set(storage);
        // SAFETY: fresh from `Box::into_raw`, freed only when the last clone
        // of this state drops, after the pipe.
        let storage = unsafe { &mut (*storage).0 };
        self.0.in_base.set(storage.as_ptr().addr());
        storage
    }
    fn move_request(&mut self, from: Range<usize>, to: usize) {
        assert!(
            !self.0.out.borrow().accepting,
            "a move while the OUT endpoint accepts"
        );
        let dest = to..to + from.len();
        self.0.store.check_clear(from.clone(), "a move from");
        self.0.store.check_clear(dest, "a move to");
        let bytes = self.0.store.read(from);
        self.0.store.write(to, &bytes);
    }
    fn in_send(&mut self, packet: *const u8, len: usize, data1: bool) {
        let offset = packet.addr().wrapping_sub(self.0.in_base.get());
        assert!(
            offset + len <= IN_QUEUE_LEN,
            "an IN packet past the storage"
        );
        let mps = if self.0.high_speed.get() { 512 } else { 64 };
        assert!(self.0.bulk_open.get(), "an IN packet on a closed bulk pair");
        assert!(len <= mps, "a packet of {len} bytes at {mps}");
        assert_eq!(offset % Self::PACKET_ALIGN, 0, "an IN packet off alignment");
        assert!(
            self.0.armed.borrow().is_none(),
            "a packet already in flight"
        );
        // SAFETY: the packet lies in the IN storage, checked above, which
        // lives for the rest of the program.
        let bytes = unsafe { core::slice::from_raw_parts(packet, len) }.to_vec();
        *self.0.armed.borrow_mut() = Some((packet, bytes.clone(), data1));
        self.push(EpOp::InSend {
            offset,
            bytes,
            data1,
        });
        if self.0.host_reads.get() {
            self.event(UsbEvent::InComplete { ep: 1 });
        }
    }
    fn in_nak(&mut self) {
        // A parked endpoint sends nothing: the host never sees the packet.
        self.0.armed.borrow_mut().take();
        self.push(EpOp::InNak);
    }
    fn in_reset_toggle(&mut self) {
        if let Some((_, _, data1)) = self.0.armed.borrow_mut().as_mut() {
            *data1 = false;
        }
        self.push(EpOp::InResetToggle);
    }
    fn out_accept(&mut self, offset: usize) {
        let (accepting, parked_at, n) = {
            let out = self.0.out.borrow();
            (out.accepting, out.at, out.partial.len())
        };
        assert!(!accepting, "an accept while the OUT endpoint accepts");
        assert!(self.0.bulk_open.get(), "an accept on a closed bulk pair");
        let park = parked_at..parked_at + self.mps();
        if n > 0 && overlaps(park.clone(), offset.saturating_sub(n)..offset) {
            self.0
                .park_over_partial
                .set(self.0.park_over_partial.get() + 1);
        }
        if self.0.refuse_before_accept.get() && park.end <= REQUEST_BUFFER_LEN {
            self.write_out(parked_at, &std::vec![0xFF; self.mps()]);
        }
        self.check_out_offset(offset);
        let mut out = self.0.out.borrow_mut();
        // The start of a request the stream ends inside sits right ahead
        // of the packet that continues it.
        let n = out.partial.len();
        assert!(offset >= n, "no room ahead of {offset} for {n} bytes");
        assert_eq!(
            self.0.store.read(offset - n..offset),
            out.partial[..],
            "the request start is not right ahead of {offset}"
        );
        out.in_use = offset - n..offset;
        out.at = offset;
        out.accepting = true;
        drop(out);
        self.push(EpOp::OutAccept { offset });
    }
    fn out_park(&mut self, offset: usize, data1: bool) {
        self.check_out_offset(offset);
        let mut out = self.0.out.borrow_mut();
        let room = offset..offset + self.mps();
        assert!(
            !overlaps(room.clone(), out.in_use.clone()),
            "parked at {room:?} over the requests at {:?}",
            out.in_use
        );
        out.at = offset;
        out.accepting = false;
        drop(out);
        self.0.rx_expect.set(data1);
        self.push(EpOp::OutPark { offset, data1 });
    }
    fn out_reset_toggle(&mut self) {
        self.0.rx_expect.set(false);
        self.push(EpOp::OutResetToggle);
    }
}

/// Protocol-server rig: the production server over the engine on the fakes.
pub mod server {
    use std::ops::Range;
    use std::vec::Vec;

    use osc_protocol::build;
    use osc_protocol::wire::{Inst, Opcode};
    use osc_servo_abi::baud::BaudRate;

    use crate::server::{MAX_RESPONSE, ProtocolServer, Rails, RecordSink};
    use osc_adapter_protocol::code::{ErrorCode, Features};
    use osc_adapter_protocol::kind::{DONE, ERROR, FRAME, OSC_EXCHANGE, OSC_STREAM};
    use osc_bus_controller::engine::BusController;

    use osc_bus_controller::testutil::{
        FakeBaud, FakeDeadline, FakeRing, FakeStore, FakeWire, TestProviders,
    };

    /// The rails of the WCH-LinkE: 3V3 and 5V, both on at boot.
    pub const BOARD_RAILS: Rails = Rails {
        present: 0b11,
        boot: 0b11,
    };
    use crate::pipe::REQUEST_BUFFER_LEN;

    /// A sink that always has room: every record in a list.
    #[derive(Default)]
    pub struct Sink {
        pub records: Vec<Vec<u8>>,
    }

    impl RecordSink for Sink {
        fn record(&mut self, build: impl FnOnce(&mut [u8]) -> usize) -> bool {
            // Stale bytes in the room: a builder must write what it sends.
            let mut room = [0xA5; MAX_RESPONSE];
            let n = build(&mut room);
            if n > 0 {
                self.records.push(room[..n].to_vec());
            }
            true
        }
    }

    /// One response record, decoded for assertions.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub enum Resp {
        Frame { seq: u16, slot: u8, bytes: Vec<u8> },
        Done { seq: u16, kind: u8, result: Vec<u8> },
        Error { seq: u16, kind: u8, code: ErrorCode },
    }

    impl Resp {
        /// Panics unless `r` is exactly one well-formed response.
        pub fn parse(r: &[u8]) -> Self {
            let len = u16::from_le_bytes([r[0], r[1]]) as usize;
            assert_eq!(len + 2, r.len(), "len covers the record");
            let seq = u16::from_le_bytes([r[3], r[4]]);
            match r[2] {
                FRAME => Resp::Frame {
                    seq,
                    slot: r[5],
                    bytes: r[6..].to_vec(),
                },
                DONE => Resp::Done {
                    seq,
                    kind: r[5],
                    result: r[6..].to_vec(),
                },
                ERROR => {
                    assert_eq!(r.len(), 7, "ERROR is kind + code");
                    Resp::Error {
                        seq,
                        kind: r[5],
                        code: ErrorCode::from_byte(r[6]),
                    }
                }
                other => panic!("response kind {other:#04x}"),
            }
        }
    }

    pub struct Rig {
        pub server: ProtocolServer,
        /// Where the bytes sent and not yet taken are in the store: the
        /// start of a request.
        pub pending: Range<usize>,
        pub store: FakeStore,
        pub bus: BusController<TestProviders>,
        pub ring: FakeRing,
        pub clock: FakeDeadline,
        pub wire: FakeWire,
        pub baud: FakeBaud,
        pub sink: Sink,
    }

    impl Rig {
        /// Sends `bytes` into the store behind the start of a request still
        /// there, clear of the frame the bus sends from, as the pipe does.
        pub fn send(&mut self, bytes: &[u8]) {
            let held = self.bus.held().map(|h| h.end());
            let Range { mut start, mut end } = self.pending.clone();
            if start == end {
                end = held.map_or(0, |h| h.max(end));
                start = end;
            }
            if end + bytes.len() + 2 > REQUEST_BUFFER_LEN {
                let partial = self.store.read(start..end);
                assert!(
                    self.bus
                        .held()
                        .is_none_or(|h| h.at > partial.len() + bytes.len() + 2),
                    "no room in the store"
                );
                self.store.write(0, &partial);
                (start, end) = (0, partial.len());
            }
            self.store.write(end, bytes);
            end += bytes.len();
            let (taken, _) = on_pipe(&mut self.server, start..end, &mut self.bus, &mut self.sink);
            self.pending = start + taken..end;
        }

        /// A new session: the server's and the held bytes' both.
        pub fn reset_session(&mut self) {
            self.pending = self.pending.end..self.pending.end;
            self.server.reset_session(&mut self.bus);
        }

        pub fn pump(&mut self) {
            self.server.pump(&mut self.bus, &mut self.sink);
        }

        /// Every response recorded since the last take.
        pub fn take(&mut self) -> Vec<Resp> {
            self.sink
                .records
                .drain(..)
                .map(|r| Resp::parse(&r))
                .collect()
        }
    }

    /// Offers `bytes` to `server` through the entry that serves the
    /// instrument requests when the feature is on.
    pub fn on_pipe(
        server: &mut ProtocolServer,
        bytes: Range<usize>,
        bus: &mut BusController<TestProviders>,
        sink: &mut impl RecordSink,
    ) -> (usize, Option<Range<usize>>) {
        #[cfg(feature = "instrument")]
        let served = server.on_pipe_instrumented(bytes, bus, sink);
        #[cfg(not(feature = "instrument"))]
        let served = server.on_pipe(bytes, bus, sink);
        served
    }

    /// A server with the chip adapter's features (rails, adapter IAP).
    pub fn rig() -> Rig {
        rig_on(&FakeStore::new())
    }

    /// [`rig`] over `store`, the fake endpoints' request buffer.
    pub fn rig_on(store: &FakeStore) -> Rig {
        let store = store.clone();
        let ring = FakeRing::new();
        let clock = FakeDeadline::new();
        let wire = FakeWire::new(&store, &ring);
        let baud = FakeBaud::default();
        let bus = BusController::new(
            ring.clone(),
            clock.clone(),
            wire.clone(),
            baud.clone(),
            store.clone(),
            BaudRate::B1000000,
        );
        Rig {
            server: ProtocolServer::new(Features::RAILS | Features::ADAPTER_IAP, BOARD_RAILS),
            pending: 0..0,
            store,
            bus,
            ring,
            clock,
            wire,
            baud,
            sink: Sink::default(),
        }
    }

    /// One request record: `len(2) kind(1) seq(2) body`.
    pub fn req(kind: u8, seq: u16, body: &[u8]) -> Vec<u8> {
        let len = 3 + body.len() as u16;
        let mut v = len.to_le_bytes().to_vec();
        v.push(kind);
        v.extend_from_slice(&seq.to_le_bytes());
        v.extend_from_slice(body);
        v
    }

    pub fn ping(seq: u16, id: u8) -> Vec<u8> {
        let inst = Inst::instruction(Opcode::Ping, 0);
        req(OSC_EXCHANGE, seq, &[id, inst.as_byte()])
    }

    /// An OSC_STREAM to servo 5 arming a burst with a WRITE.
    pub fn stream_arm(seq: u16, window_us: u32) -> Vec<u8> {
        let mut p = [0u8; 8];
        let n = build::write(&mut p, 0x0192, &[2, 0]).unwrap();
        let mut body = window_us.to_le_bytes().to_vec();
        body.extend_from_slice(&[5, Inst::instruction(Opcode::Write, 0).as_byte()]);
        body.extend_from_slice(&p[..n]);
        req(OSC_STREAM, seq, &body)
    }
}
