//! The USB pipe. It is a vendor-class device with endpoint 0 for control
//! transfers and one bulk pair (adapter-protocol sec 11). EP1 OUT carries
//! requests in, and EP1 IN carries records out. The pipe answers enumeration
//! and the vendor OPEN_SESSION request and keeps the data toggles and the
//! sessions. It receives the requests in place in its request buffer. It
//! stages the outbound records in its IN queue, and the controller sends
//! from the queue's storage. The protocol server owns the framing of the
//! bytes the pipe carries. The bus sends each frame from the request buffer,
//! so the pipe writes no packet over a frame the bus still sends from.
//!
//! The main loop polls the pipe. [`Pipe::poll`] takes one controller event
//! from the [`Endpoints`] provider and routes it to the matching `on_*`
//! handler. The controller answers NAK until the provider finishes a
//! transfer event, so a handler's answer is armed before the host sees the
//! endpoint again.

mod control;
mod in_queue;
mod out_buffer;
#[cfg(test)]
mod tests;

pub use crate::records::REQUEST_BUFFER_LEN;
pub use control::{EP0_MPS, Identity, SERIAL_MAX};
pub use in_queue::{IN_ALIGN, IN_QUEUE_LEN, InSink};

use core::ops::Range;

use osc_adapter_protocol::usb;

use crate::records::{MAX_REQUEST, MAX_RESPONSE};
use crate::traits::{Endpoints, UsbEvent};

use control::{BULK_MPS_FS, BULK_MPS_HS, Control, Ep0, MS_VENDOR_CODE};
use in_queue::{InQueue, owes_zlp};
use out_buffer::OutBuffer;

/// The time limit of the flush before the loader reset ([`Pipe::flush`]). A
/// host that stops reading after it asked for the loader loses its DONE. It
/// is the longest time the crate stalls the main loop, so a port's watchdog
/// must outlast it.
pub const FLUSH_BOUND_US: u32 = 100_000;

// The `(bmRequestType, bRequest)` pairs the pipe answers. They come from USB
// 2.0 sec 9.4, and from adapter-protocol sec 11 for OPEN_SESSION.
const GET_STATUS_DEVICE: (u8, u8) = (0x80, 0);
const GET_STATUS_INTERFACE: (u8, u8) = (0x81, 0);
const GET_STATUS_ENDPOINT: (u8, u8) = (0x82, 0);
const CLEAR_FEATURE_ENDPOINT: (u8, u8) = (0x02, 1);
const SET_ADDRESS: (u8, u8) = (0x00, 5);
const GET_DESCRIPTOR: (u8, u8) = (0x80, 6);
const GET_CONFIGURATION: (u8, u8) = (0x80, 8);
const SET_CONFIGURATION: (u8, u8) = (0x00, 9);
const GET_INTERFACE: (u8, u8) = (0x81, 10);
const SET_INTERFACE: (u8, u8) = (0x01, 11);
const MS_OS_DESCRIPTOR: (u8, u8) = (0xC0, MS_VENDOR_CODE);
const OPEN_SESSION: (u8, u8) = (0x41, usb::OPEN_SESSION);

/// The bmRequestType bit set when a request's data stage runs device to
/// host.
const DEVICE_TO_HOST: u8 = 0x80;

/// The USB pipe driver over the controller's endpoints `E`.
pub struct Pipe<E: Endpoints> {
    ep: E,
    ctl: Control,
    configured: bool,
    tx_busy: bool,
    tx_tog: bool,
    rx_tog: bool,
    out: OutBuffer,
    /// A bus reset, SET_CONFIGURATION or OPEN_SESSION since the last take.
    new_session: bool,
    queue: InQueue,
    zlp_owed: bool,
}

impl<E: Endpoints> core::fmt::Debug for Pipe<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Pipe")
            .field("configured", &self.configured)
            .field("tx_busy", &self.tx_busy)
            .field("tx_tog", &self.tx_tog)
            .field("rx_tog", &self.rx_tog)
            .field("new_session", &self.new_session)
            .field("zlp_owed", &self.zlp_owed)
            .finish_non_exhaustive()
    }
}

impl<E: Endpoints> Pipe<E> {
    /// Returns a pipe that waits for the host's bus reset. `identity` fills
    /// the product and serial number strings and the power draw.
    ///
    /// # Panics
    ///
    /// Panics if `identity` asks for more than 500 mA, its serial number is
    /// longer than [`SERIAL_MAX`] bytes, or its product string is longer than
    /// one string descriptor holds (126 UTF-16 code units).
    pub fn new(mut ep: E, identity: &Identity) -> Self {
        const {
            assert!(E::PACKET_ALIGN.is_power_of_two() && IN_ALIGN.is_multiple_of(E::PACKET_ALIGN));
            // The start of a request (shorter than a whole one), the pad
            // ahead of it and one high-speed packet fit from the base.
            assert!(MAX_REQUEST - 1 + (E::PACKET_ALIGN - 1) + BULK_MPS_HS <= REQUEST_BUFFER_LEN);
        }
        // SAFETY: the pipe owns `ep`, makes this one call on it and keeps
        // the storage.
        let queue = InQueue::new(unsafe { ep.in_storage() });
        Self {
            ep,
            ctl: Control::new(identity),
            configured: false,
            tx_busy: false,
            tx_tog: false,
            rx_tog: false,
            out: OutBuffer::new(),
            new_session: false,
            queue,
            zlp_owed: false,
        }
    }

    /// Services one pending controller event, if any. The main loop can call
    /// it at any time.
    pub fn poll(&mut self) {
        let Some(event) = self.ep.next_event() else {
            return;
        };
        match event {
            UsbEvent::BusReset => self.on_bus_reset(),
            UsbEvent::Setup(packet) => self.on_setup(packet),
            UsbEvent::InComplete { ep } => self.on_in_complete(ep),
            UsbEvent::OutComplete { ep, len, toggle_ok } => self.on_out(ep, len, toggle_ok),
        }
        self.ep.finish(event);
    }

    /// Returns true once per session opened since the last call. The pipe
    /// has already dropped the old session's records and requests.
    pub fn take_new_session(&mut self) -> bool {
        core::mem::take(&mut self.new_session)
    }

    /// Gives `f` the position in the request buffer of the requests received
    /// and not yet taken, and the IN queue. `f` returns how many of the bytes
    /// it took, at most all of them, and the bytes of the request buffer that
    /// the bus still sends from.
    /// [`ProtocolServer::on_pipe`](crate::server::ProtocolServer::on_pipe)
    /// returns both. The pipe keeps its packets clear of those bytes and of
    /// no others, so `f` passes them on as the server reports them.
    ///
    /// `f` takes whole requests while the sink has room. Thus, when `f`
    /// leaves bytes while the sink has room, those bytes are the start of a
    /// request. The endpoint then accepts the next packet directly behind
    /// them. When `f` leaves bytes while the sink is full, the endpoint stays
    /// parked and the pipe offers those bytes again. The pipe also offers
    /// bytes again while there is no room for a packet clear of the bus's
    /// frame. Returns true when `f` took bytes or when the endpoint accepts
    /// again.
    pub fn receive(
        &mut self,
        f: impl FnOnce(Range<usize>, &mut InSink<'_>) -> (usize, Option<Range<usize>>),
    ) -> bool {
        if !self.configured || !self.out.busy() {
            return false;
        }
        let mut sink = InSink {
            queue: &mut self.queue,
        };
        let unparsed = self.out.unparsed();
        let (taken, held) = f(unparsed.clone(), &mut sink);
        let taken = taken.min(unparsed.len());
        self.out.take(taken, held);
        if !self.out.drained() && !self.queue.can_reserve(MAX_RESPONSE) {
            return taken > 0;
        }
        self.try_accept() || taken > 0
    }

    /// Lets the OUT endpoint accept once there is room clear of the frame
    /// the bus sends from.
    fn try_accept(&mut self) -> bool {
        let Some((at, moved)) = self.out.settle(self.mps(), E::PACKET_ALIGN) else {
            return false;
        };
        if let Some(m) = moved {
            self.ep.move_request(m.from, m.to);
        }
        self.ep.out_accept(at);
        true
    }

    /// Returns the IN queue as the sink for engine records.
    pub fn sink(&mut self) -> InSink<'_> {
        InSink {
            queue: &mut self.queue,
        }
    }

    /// Returns true when the IN endpoint is free and a packet is due. A
    /// packet is due when the queue holds bytes, or when a burst still needs
    /// the zero-length packet that closes it.
    pub fn can_send(&self) -> bool {
        self.tx_ready() && (!self.queue.is_empty() || self.zlp_owed)
    }

    /// Arms one IN packet from the queue when [`can_send`](Self::can_send)
    /// is true. Returns true when it armed one.
    pub fn send_packet(&mut self) -> bool {
        if !self.can_send() {
            return false;
        }
        let mps = self.mps();
        let packet = self.queue.take(mps);
        self.ep.in_send(packet.as_ptr(), packet.len(), self.tx_tog);
        self.tx_busy = true;
        self.zlp_owed = owes_zlp(packet.len(), mps, self.queue.is_empty());
        true
    }

    /// Sends what the queue holds, which includes the DONE of the loader
    /// request. Returns once all of it is out or once [`FLUSH_BOUND_US`] has
    /// passed on the clock that `now` reads. `now` reads a free-running `u32`
    /// tick count at `ticks_per_us` ticks per microsecond. The port calls it
    /// before it enters its loader for
    /// [`AdapterRequest::EnterLoader`](crate::server::AdapterRequest::EnterLoader).
    pub fn flush(&mut self, mut now: impl FnMut() -> u32, ticks_per_us: u32) {
        let start = now();
        let bound = FLUSH_BOUND_US.saturating_mul(ticks_per_us);
        while now().wrapping_sub(start) < bound {
            self.poll();
            if self.tx_ready() && !self.send_packet() {
                return;
            }
        }
    }

    /// The bulk packet size at the negotiated speed.
    fn mps(&self) -> usize {
        if self.ep.high_speed() {
            BULK_MPS_HS
        } else {
            BULK_MPS_FS
        }
    }

    fn tx_ready(&self) -> bool {
        self.configured && !self.tx_busy
    }

    /// Opens a session with the bulk IN endpoint already parked on NAK. The
    /// pipe drops the old session's records, so no byte of them reaches the
    /// new session, not even inside the loader flush. The pipe also drops
    /// the old requests, and the OUT endpoint accepts again once the bus
    /// releases the old session's frame.
    fn start_session(&mut self) {
        self.tx_busy = false;
        self.queue.clear();
        self.out.restart();
        self.zlp_owed = false;
        self.new_session = true;
    }

    fn on_bus_reset(&mut self) {
        self.ep.ep0_reset();
        self.ctl.state = Ep0::Idle;
        self.close_bulk_pair();
    }

    /// Parks EP1 until SET_CONFIGURATION enables it again, and ends the
    /// session on it. An unconfigured device has no bulk pair (USB 2.0 sec
    /// 9.1.1.5), and the outstanding bus request ends with the session.
    fn close_bulk_pair(&mut self) {
        self.ep.close_bulk();
        self.configured = false;
        self.start_session();
    }

    // --- control pipe -------------------------------------------------------

    fn on_setup(&mut self, setup: [u8; 8]) {
        self.ep.ep0_out_nak();
        self.ep.ep0_in_nak();

        let req_type = setup[0];
        let request = setup[1];
        let value = u16::from_le_bytes([setup[2], setup[3]]);
        let index = u16::from_le_bytes([setup[4], setup[5]]);
        let length = u16::from_le_bytes([setup[6], setup[7]]) as usize;

        // A SETUP mid-transfer aborts the old transfer (control-pipe rule).
        self.ctl.state = Ep0::Idle;

        // No request of this device has an OUT data stage. The pipe stalls a
        // host-to-device request that announces one as a request error (USB
        // 2.0 sec 9.2.7) before its action runs.
        if req_type & DEVICE_TO_HOST == 0 && length != 0 {
            self.ep0_stall();
            return;
        }

        let reply: Option<usize> = match (req_type, request) {
            GET_DESCRIPTOR => {
                let mps = self.mps();
                self.ctl.load_descriptor(
                    (value >> 8) as u8,
                    (value & 0xFF) as u8,
                    mps,
                    E::HIGH_SPEED_CAPABLE,
                )
            }
            GET_STATUS_DEVICE | GET_STATUS_INTERFACE | GET_STATUS_ENDPOINT => {
                self.ctl.stage[..2].copy_from_slice(&[0, 0]);
                Some(2)
            }
            // The provider holds the address until the status stage.
            SET_ADDRESS => {
                self.ep.set_address((value & 0x7F) as u8);
                Some(0)
            }
            SET_CONFIGURATION => match value {
                0 => {
                    self.close_bulk_pair();
                    Some(0)
                }
                1 => {
                    self.configure_bulk();
                    Some(0)
                }
                _ => None,
            },
            GET_CONFIGURATION => {
                self.ctl.stage[0] = self.configured as u8;
                Some(1)
            }
            // One interface, one alternate setting.
            GET_INTERFACE => {
                self.ctl.stage[0] = 0;
                Some(1)
            }
            SET_INTERFACE if value == 0 => Some(0),
            // CLEAR_FEATURE(ENDPOINT_HALT) puts the toggle of the named EP1
            // endpoint back to DATA0, in the pipe and in the endpoint's
            // register. Otherwise nothing rewrites the register until the
            // next packet, and the packets in between are taken for
            // duplicates.
            CLEAR_FEATURE_ENDPOINT if value == 0 => {
                match index as u8 {
                    0x01 => {
                        self.rx_tog = false;
                        self.ep.out_reset_toggle();
                    }
                    0x81 => {
                        self.tx_tog = false;
                        self.ep.in_reset_toggle();
                    }
                    _ => {}
                }
                Some(0)
            }
            // The MS OS 2.0 descriptor set.
            MS_OS_DESCRIPTOR if index == 7 => Some(control::ms_os_desc(&mut self.ctl.stage)),
            OPEN_SESSION if self.configured && index == 0 => {
                self.open_session();
                Some(0)
            }
            _ => None,
        };

        match reply {
            None => self.ep0_stall(),
            Some(0) if length == 0 => {
                // A no-data request gets a zero-length status IN on DATA1.
                self.ep.ep0_send(&[], true);
                self.ctl.state = Ep0::StatusIn;
            }
            Some(n) => {
                self.ctl.state = Ep0::DataIn {
                    pos: 0,
                    len: n.min(length),
                    zlp: n < length,
                };
                self.ctl.tog = true;
                self.ep0_send_chunk();
            }
        }
    }

    /// Sends the next chunk of the data stage, or the zero-length packet that
    /// closes it once the data is out.
    fn ep0_send_chunk(&mut self) {
        let Ep0::DataIn { pos, len, zlp } = self.ctl.state else {
            return;
        };
        let n = (len - pos).min(EP0_MPS);
        self.ep
            .ep0_send(&self.ctl.stage[pos..pos + n], self.ctl.tog);
        self.ctl.state = Ep0::DataIn {
            pos: pos + n,
            len,
            zlp: zlp && n == EP0_MPS,
        };
        self.ctl.tog = !self.ctl.tog;
    }

    fn ep0_stall(&mut self) {
        self.ep.ep0_stall();
        self.ctl.state = Ep0::Idle;
    }

    fn on_in_complete(&mut self, ep: u8) {
        match ep {
            0 => match self.ctl.state {
                Ep0::DataIn { pos, len, zlp } if pos < len || zlp => self.ep0_send_chunk(),
                Ep0::DataIn { .. } => {
                    // The data phase is done. Arm the zero-length status OUT.
                    self.ep.ep0_expect_status();
                    self.ctl.state = Ep0::StatusOut;
                }
                Ep0::StatusIn => {
                    self.ep.ep0_in_nak();
                    self.ctl.state = Ep0::Idle;
                }
                _ => {}
            },
            1 => {
                self.tx_tog = !self.tx_tog;
                self.ep.in_nak();
                self.tx_busy = false;
                self.queue.release();
            }
            _ => {}
        }
    }

    fn on_out(&mut self, ep: u8, len: usize, toggle_ok: bool) {
        match ep {
            0 if self.ctl.state == Ep0::StatusOut => {
                self.ep.ep0_out_nak();
                self.ctl.state = Ep0::Idle;
            }
            1 => {
                if !toggle_ok {
                    // A duplicate packet after a lost ACK. The pipe keeps its
                    // toggle and the endpoint stays armed with ACK. The
                    // host's retry arrives with the right toggle.
                    return;
                }
                self.rx_tog = !self.rx_tog;
                let mps = self.mps();
                let at = self.out.on_packet(len, mps, E::PACKET_ALIGN);
                self.ep.out_park(at, self.rx_tog);
            }
            _ => {}
        }
    }

    // --- bulk pair ----------------------------------------------------------

    fn configure_bulk(&mut self) {
        let mps = self.mps();
        self.ep.open_bulk(mps);
        self.rx_tog = false;
        self.tx_tog = false;
        self.start_session();
        self.configured = true;
        self.accept_or_park();
    }

    /// Drops the bulk pair's in-flight packets. Both toggles stay as they
    /// are. The host keeps its own toggles across a reopen, and an IN packet
    /// that was never ACKed never advanced the pipe's toggle.
    fn open_session(&mut self) {
        self.ep.in_nak();
        self.start_session();
        // The OUT endpoint may be accepting, so it parks before its address
        // moves.
        let at = self.out.park_room(self.mps(), E::PACKET_ALIGN);
        self.ep.out_park(at, self.rx_tog);
        self.try_accept();
    }

    /// Accepts at once if there is room clear of the frame last reported.
    /// Otherwise it parks where a refused packet hits no byte in use. The
    /// event being handled is a SETUP. The manual does not say whether the
    /// controller answers NAK on endpoint 1 until that event is finished, so
    /// that the OUT endpoint moves with no packet on its way. A CH32V305 was seen to
    /// answer the first request of every new session opened into a running
    /// stream.
    fn accept_or_park(&mut self) {
        if !self.try_accept() {
            let at = self.out.park_room(self.mps(), E::PACKET_ALIGN);
            self.ep.out_park(at, self.rx_tog);
        }
    }
}
