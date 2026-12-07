//! The interfaces the adapter's own drivers run on: the USB endpoints under
//! the pipe and the digital output the board's LED and rails are driven
//! through. Chip providers implement them over real peripherals, tests
//! over recording fakes. The engine's interfaces are in
//! `osc_bus_controller::traits`.

use core::ops::Range;

use crate::pipe::IN_QUEUE_LEN;

/// One event of the USB device controller, as the [`Endpoints`] provider
/// reads it off the controller's flags. Each serviced flag gives one event.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum UsbEvent {
    /// The host reset the bus.
    BusReset,
    /// A SETUP packet arrived on endpoint 0. It carries the packet's 8 bytes.
    Setup([u8; 8]),
    /// The IN packet armed on endpoint `ep` went out.
    InComplete {
        /// The endpoint number.
        ep: u8,
    },
    /// An OUT packet of `len` bytes arrived on endpoint `ep`. `toggle_ok` is
    /// false for a packet on the wrong data toggle, which is a host retry of
    /// a packet already taken.
    OutComplete {
        /// The endpoint number.
        ep: u8,
        /// The packet's length in bytes.
        len: usize,
        /// The packet carried the data toggle expected.
        toggle_ok: bool,
    },
}

/// The USB device controller as the pipe driver uses it: endpoint 0 for
/// control transfers and one bulk pair on endpoint 1.
///
/// The driver is written for a controller that moves packets to and from
/// RAM by DMA and leaves the data toggles and the NAK timing to software.
/// A port meets these requirements:
///
/// - Data toggles. The driver keeps the toggle of every endpoint. Each
///   packet goes out on the toggle the driver passes (`data1`), and a
///   received packet on the wrong toggle is given with `toggle_ok` false. A
///   controller that keeps its toggles in hardware sets them to the toggle
///   passed, and [`in_reset_toggle`](Endpoints::in_reset_toggle),
///   [`out_reset_toggle`](Endpoints::out_reset_toggle) and
///   [`open_bulk`](Endpoints::open_bulk) put them back to DATA0.
/// - Events taken and finished. While a transfer event is taken and not
///   yet finished, the host gets NAK on that endpoint, so the driver arms
///   its answer before the host can see the endpoint again. A controller
///   that does not hold the host off by itself is held off by its provider
///   from [`next_event`](Endpoints::next_event) to
///   [`finish`](Endpoints::finish).
/// - Buffers. The provider owns every buffer the controller reads or
///   writes: endpoint 0's, the IN storage and the request buffer. The
///   driver names a bulk IN packet by its address in the IN storage and an
///   OUT packet by its offset in the request buffer, each a multiple of
///   [`PACKET_ALIGN`](Endpoints::PACKET_ALIGN).
/// - Packet memory. A controller that sends and receives only from memory
///   of its own still works on the driver's buffers in RAM, so its provider
///   copies each way. It copies an OUT packet into the request buffer at
///   the accepted offset before it gives the `OutComplete`, and an IN
///   packet out of the IN storage in [`in_send`](Endpoints::in_send). A
///   packet the controller refuses then never reaches the request buffer,
///   which is what [`out_park`](Endpoints::out_park) asks for.
/// - The device address, as [`set_address`](Endpoints::set_address) says.
/// - The speed, as [`HIGH_SPEED_CAPABLE`](Endpoints::HIGH_SPEED_CAPABLE)
///   and [`high_speed`](Endpoints::high_speed) say.
pub trait Endpoints {
    /// True for a controller that can run at high speed, also when the USB
    /// connection runs at full speed. A controller that cannot has DEVICE_QUALIFIER
    /// stalled (USB 2.0 sec 9.6.2).
    const HIGH_SPEED_CAPABLE: bool;
    /// The alignment, a power of two, of every bulk packet the driver
    /// passes ([`in_send`](Self::in_send),
    /// [`out_accept`](Self::out_accept), [`out_park`](Self::out_park)) and
    /// of the buffers they lie in. It divides
    /// [`IN_ALIGN`](crate::pipe::IN_ALIGN).
    const PACKET_ALIGN: usize;

    /// Takes the next controller event. A flag that needs no driver action
    /// (a suspend, a token the device does not use) is cleared here and
    /// gives `None`. A transfer flag set beside a SETUP's flag is given
    /// first: its transaction ended before the SETUP's, so it belongs to the
    /// session the SETUP may close.
    fn next_event(&mut self) -> Option<UsbEvent>;
    /// Clears the flag behind `event`, and no other. Called once the driver
    /// has armed its answer to it. A SETUP's flag set beside a transfer flag
    /// stays set, and [`next_event`](Self::next_event) gives it once the
    /// transfer is finished. A finished bus reset leaves the device at
    /// address 0.
    fn finish(&mut self, event: UsbEvent);
    /// Returns true when the USB connection runs at high speed.
    fn high_speed(&self) -> bool;
    /// Takes the address a SET_ADDRESS request assigns. Called while the
    /// driver handles the request's SETUP, before its status stage. The
    /// device keeps its old address until that status stage completes, and
    /// takes the new one after it (USB 2.0 sec 9.4.6). The provider of a
    /// controller that times the change itself hands the address over here.
    /// The provider of one that takes a new address at once holds it until
    /// the IN completion of the status stage is finished. A held address is
    /// dropped by the next SETUP or bus reset.
    fn set_address(&mut self, addr: u8);

    /// Points endpoint 0 at its buffer and parks both directions on NAK.
    fn ep0_reset(&mut self);
    /// Sends `bytes` (at most one endpoint 0 packet) on the given toggle.
    fn ep0_send(&mut self, bytes: &[u8], data1: bool);
    /// Parks endpoint 0 IN on NAK.
    fn ep0_in_nak(&mut self);
    /// Parks endpoint 0 OUT on NAK.
    fn ep0_out_nak(&mut self);
    /// Parks endpoint 0 IN on NAK and accepts the zero-length status OUT on
    /// DATA1.
    fn ep0_expect_status(&mut self);
    /// Stalls both directions of endpoint 0 until the next SETUP.
    fn ep0_stall(&mut self);

    /// Enables the bulk pair with `mps`-byte packets: both directions wait
    /// on NAK with DATA0.
    fn open_bulk(&mut self, mps: usize);
    /// Disables the bulk pair and parks both directions on NAK.
    fn close_bulk(&mut self);
    /// Returns the IN storage of [`IN_QUEUE_LEN`] bytes, aligned to
    /// [`PACKET_ALIGN`](Self::PACKET_ALIGN). The pipe calls it once, when
    /// it is made, and keeps the storage for the rest of the program. The
    /// bytes of an armed IN packet are not written until its IN completes
    /// or the endpoint is parked.
    ///
    /// # Safety
    ///
    /// The caller calls it at most once on a provider. A second call gives
    /// a second `&mut` to the same storage. A provider whose storage is a
    /// static makes its constructor `unsafe`, so a program holds one
    /// provider.
    unsafe fn in_storage(&mut self) -> &'static mut [u8; IN_QUEUE_LEN];
    /// Copies the bytes at `from` of the request buffer to `to`, as
    /// `slice::copy_within` does, and makes no reference to the buffer. The
    /// buffer is [`REQUEST_BUFFER_LEN`](crate::pipe::REQUEST_BUFFER_LEN)
    /// bytes, aligned to [`PACKET_ALIGN`](Self::PACKET_ALIGN), the same
    /// memory the bus's
    /// [`FrameStore`](osc_bus_controller::traits::FrameStore) sends frames
    /// from. The driver moves only bytes it owns, while the OUT endpoint is
    /// parked, and never over a frame the bus sends from.
    ///
    /// # Panics
    ///
    /// Panics if either span reaches past the buffer.
    fn move_request(&mut self, from: Range<usize>, to: usize);
    /// Arms the `len` bytes of the IN storage at `packet` on the given
    /// toggle: the endpoint's DMA address, then the length, then ACK.
    /// `packet` points into the IN storage and is a multiple of
    /// [`PACKET_ALIGN`](Self::PACKET_ALIGN).
    fn in_send(&mut self, packet: *const u8, len: usize, data1: bool);
    /// Parks the bulk IN endpoint on NAK.
    fn in_nak(&mut self);
    /// Sets the bulk IN endpoint's toggle to DATA0 and leaves its response
    /// as it is, so an armed packet goes out on DATA0.
    fn in_reset_toggle(&mut self);
    /// Points the bulk OUT endpoint at `offset` of the request buffer, then
    /// lets it accept the next packet there. `offset` is a multiple of
    /// [`PACKET_ALIGN`](Self::PACKET_ALIGN) with room for one packet behind
    /// it. The endpoint
    /// is parked when this is called. The address is written from the main
    /// loop with no flag pending, so a packet the endpoint refuses may be on
    /// its way meanwhile (see [`out_park`](Self::out_park)).
    fn out_accept(&mut self, offset: usize);
    /// Parks the bulk OUT endpoint on NAK, points it at `offset` of the
    /// request buffer and sets the toggle the next packet must carry.
    /// `offset` is as for [`out_accept`](Self::out_accept), and the room
    /// behind it holds no byte in use, so a packet the endpoint refuses
    /// changes nothing even if the controller writes it.
    ///
    /// Three windows rely on the controller not writing a packet it refuses
    /// with NAK at all, and on it taking a new address at once. The manual
    /// states neither. A CH32V305 was seen to keep to both: a host wrote
    /// transfers of 40 KB without reading until the endpoint parked for
    /// good, 600 times at full speed and 600 at high speed, which opens
    /// all three windows, and every request was answered whole. A port to
    /// another controller has to show the same of it, or keep every byte
    /// in use out of the parked room in these windows too.
    ///
    /// - Between an OUT completion and its service the endpoint still
    ///   points at the packet just received, so a refused packet lands on
    ///   that packet.
    /// - With the buffer run to its end the endpoint parks at the base, and
    ///   the driver may move the start of a request to the base before the
    ///   accept. The moved bytes then lie under the parked address until
    ///   [`out_accept`](Self::out_accept) rewrites it, and a refused packet
    ///   written in between overwrites the request start.
    /// - [`out_accept`](Self::out_accept) rewrites the address with no flag
    ///   pending. A refused packet in flight at that moment may be written
    ///   at the old address, the new one or across both.
    fn out_park(&mut self, offset: usize, data1: bool);
    /// Sets the toggle the bulk OUT endpoint expects to DATA0 and leaves its
    /// response and address as they are.
    fn out_reset_toggle(&mut self);
}

/// Two-state level of a digital line.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum Level {
    /// The low level.
    Low,
    /// The high level.
    High,
}

impl Level {
    /// Returns the other level.
    pub const fn inverted(self) -> Self {
        match self {
            Level::Low => Level::High,
            Level::High => Level::Low,
        }
    }
}

/// Drives one digital output. The provider binds one instance to one pin,
/// and the caller knows which level is active.
pub trait DigitalOut {
    /// Drives the pin to `level`.
    fn set(&mut self, level: Level);
}
