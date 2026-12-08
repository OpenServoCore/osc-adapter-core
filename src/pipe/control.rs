//! Endpoint 0. The pipe answers each request in `Pipe::on_setup`. This
//! module holds what it answers with: the descriptors and the state of the
//! control transfer in progress.
//!
//! The USB identity 1209:0001 is the testing PID of pid.codes, for
//! pre-release use only. The switch to a permanent PID must bump bcdDevice,
//! because Windows caches MS OS descriptors per VID, PID and bcdDevice. The
//! MS OS 2.0 descriptors go in the BOS, so WinUSB binds with no driver
//! install. macOS and Linux ignore them.

use osc_adapter_protocol::usb::{
    EP_IN, EP_OUT, INTERFACE, INTERFACE_CLASS, INTERFACE_PROTOCOL, INTERFACE_STRING,
    INTERFACE_SUBCLASS, PID, VID,
};

/// Endpoint 0 packet size, and the size of the provider's endpoint 0
/// buffer.
pub const EP0_MPS: usize = 64;
pub(super) const BULK_MPS_HS: usize = 512;
pub(super) const BULK_MPS_FS: usize = 64;

/// MS OS 2.0 vendor code (arbitrary, echoed from the BOS platform blob).
pub(super) const MS_VENDOR_CODE: u8 = 0x20;

const DESC_DEVICE: u8 = 1;
const DESC_CONFIG: u8 = 2;
const DESC_STRING: u8 = 3;
const DESC_QUALIFIER: u8 = 6;
const DESC_OTHER_SPEED: u8 = 7;
const DESC_BOS: u8 = 0x0F;

#[rustfmt::skip]
const DEVICE_DESC: [u8; 18] = [
    18, DESC_DEVICE,
    0x10, 0x02,             // bcdUSB 2.10 (BOS-capable)
    // The class is at the interface, so it is 00 here. A device-level vendor
    // class gets no OS composite driver, so nothing ever configures the
    // device (measured).
    0x00, 0x00, 0x00,
    EP0_MPS as u8,
    (VID & 0xFF) as u8, (VID >> 8) as u8,
    (PID & 0xFF) as u8, (PID >> 8) as u8,
    0x00, 0x01,             // bcdDevice 1.00
    1, 2, 3,                // manufacturer / product / serial strings
    1,                      // one configuration
];

/// The index of iSerialNumber in DEVICE_DESC.
const I_SERIAL_NUMBER: usize = 16;

#[rustfmt::skip]
const QUALIFIER_DESC: [u8; 10] = [
    10, DESC_QUALIFIER,
    0x00, 0x02,             // bcdUSB 2.00
    0x00, 0x00, 0x00,
    EP0_MPS as u8,
    1, 0,
];

/// The configuration, the interface and the two bulk endpoints. `mps`
/// depends on the speed, and `max_power` is in units of 2 mA. `kind` is
/// `DESC_CONFIG`, or
/// `DESC_OTHER_SPEED` for the same configuration at the other speed.
fn config_desc(dst: &mut [u8], kind: u8, mps: usize, max_power: u8) -> usize {
    #[rustfmt::skip]
    let desc: [u8; 32] = [
        9, kind, 32, 0,
        1,                  // one interface
        1,                  // bConfigurationValue
        0,
        0x80,               // bus powered
        max_power,
        // interface 0: the protocol's class triple (adapter-protocol sec 11)
        9, 4, INTERFACE, 0, 2, INTERFACE_CLASS, INTERFACE_SUBCLASS, INTERFACE_PROTOCOL, 4,
        // EP1 OUT bulk
        7, 5, EP_OUT, 0x02, (mps & 0xFF) as u8, (mps >> 8) as u8, 0,
        // EP1 IN bulk
        7, 5, EP_IN, 0x02, (mps & 0xFF) as u8, (mps >> 8) as u8, 0,
    ];
    dst[..32].copy_from_slice(&desc);
    32
}

/// BOS with the MS OS 2.0 platform capability (UUID per Microsoft spec).
#[rustfmt::skip]
const BOS_DESC: [u8; 33] = [
    5, DESC_BOS, 33, 0, 1,
    28, 0x10, 0x05, 0x00,
    // MS OS 2.0 platform capability UUID D8DD60DF-4589-4CC7-9CD2-659D9E648A9F
    0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
    0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
    0x00, 0x00, 0x03, 0x06, // Windows 8.1+
    (MS_OS_DESC_LEN & 0xFF) as u8, (MS_OS_DESC_LEN >> 8) as u8,
    MS_VENDOR_CODE,
    0,                      // no alternate enumeration
];

const MS_OS_DESC_LEN: usize = 10 + 20 + 132;

/// The MS OS 2.0 descriptor set. It holds the header, the WINUSB compatible
/// ID and the DeviceInterfaceGUIDs registry property that clients enumerate
/// by.
pub(super) fn ms_os_desc(dst: &mut [u8]) -> usize {
    let mut n = 0;
    let mut put = |bytes: &[u8]| {
        dst[n..n + bytes.len()].copy_from_slice(bytes);
        n += bytes.len();
    };
    // set header
    put(&[10, 0, 0x00, 0x00, 0x00, 0x00, 0x03, 0x06]);
    put(&(MS_OS_DESC_LEN as u16).to_le_bytes());
    // compatible ID: WINUSB
    put(&[20, 0, 0x03, 0x00]);
    put(b"WINUSB\0\0");
    put(&[0; 8]);
    // registry property: DeviceInterfaceGUIDs = REG_MULTI_SZ {GUID}
    put(&(132u16).to_le_bytes());
    put(&[0x04, 0x00, 0x07, 0x00, 42, 0]);
    for c in "DeviceInterfaceGUIDs\0".bytes() {
        put(&[c, 0]);
    }
    put(&(80u16).to_le_bytes());
    for c in "{9db9fbf2-52f6-4e87-9d3d-6e8e29ef6b5e}\0\0".bytes() {
        put(&[c, 0]);
    }
    debug_assert!(n == MS_OS_DESC_LEN);
    n
}

const STR_MANUFACTURER: &str = "OpenServoCore";

/// The most UTF-16 code units of a string descriptor, whose bLength is one
/// byte.
const STRING_UNITS_MAX: usize = (u8::MAX as usize - 2) / 2;

/// The longest serial number [`Identity`] takes, in bytes.
pub const SERIAL_MAX: usize = 16;

/// What the device descriptors say about the board the pipe runs on.
#[derive(Debug)]
pub struct Identity<'a> {
    /// The product string, at most 126 UTF-16 code units. That is the most
    /// one string descriptor holds.
    pub product: &'static str,
    /// The serial number, at most [`SERIAL_MAX`] bytes, such as the chip's
    /// unique ID. The serial number string is its bytes in lowercase hex,
    /// two digits each, in order. An empty one gives the device no serial
    /// number string.
    pub serial: &'a [u8],
    /// The largest current the board draws from the bus, in mA, at most
    /// 500. It counts what the board feeds its target, such as a powered
    /// rail. The descriptor rounds it up to units of 2 mA.
    pub max_power_ma: u16,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Ep0 {
    Idle,
    /// Sends `stage[pos..len]` to the host, 64 B per IN. `zlp` marks a data
    /// stage shorter than wLength. Such a stage that ends on a full packet
    /// ends with a zero-length packet (USB 2.0 sec 8.5.3.2).
    DataIn {
        pos: usize,
        len: usize,
        zlp: bool,
    },
    /// A zero-length OUT closes an IN data phase.
    StatusOut,
    /// A zero-length IN closes a no-data request.
    StatusIn,
}

pub(super) struct Control {
    pub(super) state: Ep0,
    /// The toggle of the next data-stage packet.
    pub(super) tog: bool,
    /// The data stage of the request in progress.
    pub(super) stage: [u8; 256],
    serial: [u8; SERIAL_MAX],
    serial_len: usize,
    product: &'static str,
    /// bMaxPower, in units of 2 mA.
    max_power: u8,
}

impl Control {
    pub(super) fn new(identity: &Identity) -> Self {
        assert!(
            identity.max_power_ma <= 500,
            "USB 2.0 caps bMaxPower at 500 mA"
        );
        let mut serial = [0; SERIAL_MAX];
        let Some(head) = serial.get_mut(..identity.serial.len()) else {
            panic!("a serial number past SERIAL_MAX");
        };
        head.copy_from_slice(identity.serial);
        assert!(
            identity.product.encode_utf16().count() <= STRING_UNITS_MAX,
            "a product string past one string descriptor"
        );
        Self {
            state: Ep0::Idle,
            tog: true,
            stage: [0; 256],
            serial,
            serial_len: identity.serial.len(),
            product: identity.product,
            max_power: identity.max_power_ma.div_ceil(2) as u8,
        }
    }

    /// Writes descriptor `kind` number `idx` into the stage and returns its
    /// length, or `None` for a descriptor the device does not have. A
    /// device that cannot run at high speed has neither the qualifier nor
    /// the other-speed configuration.
    pub(super) fn load_descriptor(
        &mut self,
        kind: u8,
        idx: u8,
        mps: usize,
        high_speed_capable: bool,
    ) -> Option<usize> {
        match kind {
            DESC_DEVICE => {
                self.stage[..18].copy_from_slice(&DEVICE_DESC);
                if self.serial_len == 0 {
                    self.stage[I_SERIAL_NUMBER] = 0;
                }
                Some(18)
            }
            DESC_CONFIG => Some(config_desc(
                &mut self.stage,
                DESC_CONFIG,
                mps,
                self.max_power,
            )),
            DESC_QUALIFIER if high_speed_capable => {
                self.stage[..10].copy_from_slice(&QUALIFIER_DESC);
                Some(10)
            }
            // The qualifier announces one configuration at the other speed
            // (USB 2.0 sec 9.6.4).
            DESC_OTHER_SPEED if high_speed_capable => {
                let other = if mps == BULK_MPS_HS {
                    BULK_MPS_FS
                } else {
                    BULK_MPS_HS
                };
                Some(config_desc(
                    &mut self.stage,
                    DESC_OTHER_SPEED,
                    other,
                    self.max_power,
                ))
            }
            DESC_BOS => {
                self.stage[..33].copy_from_slice(&BOS_DESC);
                Some(33)
            }
            DESC_STRING => {
                let n = match idx {
                    0 => {
                        self.stage[2..4].copy_from_slice(&[0x09, 0x04]); // en-US
                        4
                    }
                    1 => self.utf16_string(STR_MANUFACTURER),
                    2 => self.utf16_string(self.product),
                    3 if self.serial_len > 0 => self.serial_string(),
                    4 => self.utf16_string(INTERFACE_STRING),
                    _ => return None,
                };
                self.stage[0] = n as u8;
                self.stage[1] = DESC_STRING;
                Some(n)
            }
            _ => None,
        }
    }

    /// Writes the serial number in hex as a string descriptor body and
    /// returns the total length.
    fn serial_string(&mut self) -> usize {
        let digits = b"0123456789abcdef";
        let mut at = 2;
        for &b in self.serial.get(..self.serial_len).unwrap_or_default() {
            for nibble in [b >> 4, b & 0xF] {
                self.stage[at] = digits[nibble as usize];
                self.stage[at + 1] = 0;
                at += 2;
            }
        }
        at
    }

    /// Writes `s` in UTF-16LE as a string descriptor body and returns the
    /// total length.
    fn utf16_string(&mut self, s: &str) -> usize {
        let mut n = 2;
        let (units, _) = self.stage[2..].as_chunks_mut::<2>();
        for (unit, at) in s.encode_utf16().zip(units) {
            *at = unit.to_le_bytes();
            n += 2;
        }
        n
    }
}
