//! The pipe against the fake endpoints: the test plays the host.

use std::cell::Cell;
use std::collections::VecDeque;
use std::vec;
use std::vec::Vec;

use osc_adapter_protocol::EncodeError;
use osc_adapter_protocol::code::ErrorCode;
use osc_adapter_protocol::envelope::{HEADER, SEQ_NONE};
use osc_adapter_protocol::kind::{self, ADAPTER_IAP};
use osc_adapter_protocol::response;
use osc_adapter_protocol::result::Encode;
use osc_adapter_protocol::usb::{OPEN_SESSION, PID, VID};
use osc_protocol::buf::FrameBuf;
use osc_protocol::build;
use osc_protocol::wire::{Id, Inst, Opcode};

use super::*;
use crate::server::{AdapterRequest, MAX_REQUEST, MAX_RESPONSE, RecordSink};
use crate::testutil::server::{Resp, Rig, on_pipe, req, rig_on};
use crate::testutil::{EpOp, FakeEndpoints};
use crate::traits::UsbEvent;
use osc_bus_controller::testutil::WireOp;

const UID: [u8; 12] = [
    0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0xDE, 0xAD, 0xBE, 0xEF,
];

/// The two bulk packet sizes, as (high speed, packet size).
const SPEEDS: [(bool, usize); 2] = [(true, 512), (false, 64)];

fn pipe(high_speed: bool) -> (Pipe<FakeEndpoints>, FakeEndpoints) {
    let ep = FakeEndpoints::new(high_speed);
    let identity = Identity {
        product: "osc-test",
        serial: &UID,
        max_power_ma: 500,
    };
    (Pipe::new(ep.clone(), &identity), ep)
}

fn setup(req_type: u8, request: u8, value: u16, index: u16, length: u16) -> UsbEvent {
    let mut p = [req_type, request, 0, 0, 0, 0, 0, 0];
    p[2..4].copy_from_slice(&value.to_le_bytes());
    p[4..6].copy_from_slice(&index.to_le_bytes());
    p[6..8].copy_from_slice(&length.to_le_bytes());
    UsbEvent::Setup(p)
}

fn get_descriptor(kind: u8, idx: u8, length: u16) -> UsbEvent {
    setup(0x80, 6, (kind as u16) << 8 | idx as u16, 0, length)
}

const EP0_IN: UsbEvent = UsbEvent::InComplete { ep: 0 };
const EP0_OUT: UsbEvent = UsbEvent::OutComplete {
    ep: 0,
    len: 0,
    toggle_ok: true,
};
const EP1_IN: UsbEvent = UsbEvent::InComplete { ep: 1 };

/// Feeds `event` and returns the calls the pipe made for it.
fn step(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, event: UsbEvent) -> Vec<EpOp> {
    ep.clear();
    ep.event(event);
    p.poll();
    ep.log()
}

/// A whole control read: the SETUP, then an IN per chunk, then the status
/// OUT. Returns the data stage as the host reassembles it.
fn control_read(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, setup: UsbEvent) -> Vec<u8> {
    control_read_packets(p, ep, setup).concat()
}

/// [`control_read`], returning the data stage packet by packet, a
/// zero-length packet included.
fn control_read_packets(
    p: &mut Pipe<FakeEndpoints>,
    ep: &FakeEndpoints,
    setup: UsbEvent,
) -> Vec<Vec<u8>> {
    let mut packets = Vec::new();
    let mut ops = step(p, ep, setup);
    loop {
        let mut sent = None;
        for op in &ops {
            match op {
                EpOp::Ep0Send { bytes, .. } => sent = Some(bytes.clone()),
                EpOp::Ep0ExpectStatus => {
                    let ops = step(p, ep, EP0_OUT);
                    assert_eq!(ops, [EpOp::Ep0OutNak, EpOp::Finish(EP0_OUT)]);
                    return packets;
                }
                EpOp::Ep0Stall => panic!("stalled"),
                _ => {}
            }
        }
        packets.push(sent.expect("a chunk or the status stage"));
        ops = step(p, ep, EP0_IN);
    }
}

/// A no-data control request through its status stage.
fn control_write(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, setup: UsbEvent) -> Vec<EpOp> {
    let mut ops = step(p, ep, setup);
    assert!(
        ops.contains(&EpOp::Ep0Send {
            bytes: vec![],
            data1: true
        }),
        "a zero-length status IN on DATA1: {ops:?}"
    );
    ops.extend(step(p, ep, EP0_IN));
    ops
}

/// Bus reset, address, configuration, and the session they opened taken.
fn enumerated(high_speed: bool) -> (Pipe<FakeEndpoints>, FakeEndpoints) {
    let (mut p, ep) = pipe(high_speed);
    step(&mut p, &ep, UsbEvent::BusReset);
    control_write(&mut p, &ep, setup(0x00, 5, 9, 0, 0));
    control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
    assert!(p.take_new_session());
    ep.clear();
    (p, ep)
}

/// Queues `bytes` through the sink the server writes to, as records of at
/// most one slot each.
fn queue(p: &mut Pipe<FakeEndpoints>, bytes: &[u8]) {
    let mut sink = p.sink();
    for record in bytes.chunks(MAX_RESPONSE) {
        assert!(sink.record(|room| put(room, record)), "room");
    }
}

/// Queues one record if the sink has a slot for it.
fn try_queue(p: &mut Pipe<FakeEndpoints>, record: &[u8]) -> bool {
    p.sink().record(|room| put(room, record))
}

/// Writes `record` at the front of `room` and returns its length.
fn put(room: &mut [u8], record: &[u8]) -> usize {
    room[..record.len()].copy_from_slice(record);
    record.len()
}

/// The host takes the armed IN packet.
fn host_takes(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) {
    ep.event(EP1_IN);
    p.poll();
}

/// Sends until the queue is drained and the burst closed, the host taking
/// every packet. Returns the packets.
fn drain(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) -> Vec<(Vec<u8>, bool)> {
    ep.clear();
    while p.can_send() {
        p.send_packet();
        ep.event(EP1_IN);
        p.poll();
    }
    ep.in_packets()
}

/// One burst of `bytes`, the host taking every packet. Returns the packets.
fn send(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, bytes: &[u8]) -> Vec<(Vec<u8>, bool)> {
    queue(p, bytes);
    drain(p, ep)
}

/// Arms an IN packet of `bytes` that the host does not take.
fn arm(p: &mut Pipe<FakeEndpoints>, bytes: &[u8]) {
    queue(p, bytes);
    p.send_packet();
}

/// One whole request of `len` bytes, `len` 5 or more.
fn request(seq: u16, len: usize) -> Vec<u8> {
    req(kind::GET_INFO, seq, &vec![0x5A; len - 5])
}

/// The toggle of the last OUT park since the last clear.
fn parked_on(ep: &FakeEndpoints) -> Option<bool> {
    ep.log().iter().rev().find_map(|op| match op {
        EpOp::OutPark { data1, .. } => Some(*data1),
        _ => None,
    })
}

/// The bytes of the OUT packet waiting, if any, and the endpoint let go.
fn take_out(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) -> Option<Vec<u8>> {
    let mut got = None;
    p.receive(|bytes, _| {
        let n = bytes.len();
        got = Some(ep.store().read(bytes));
        ep.store().report_held(None);
        (n, None)
    });
    got
}

/// Offers the requests waiting to the server, as the main loop does.
fn serve(p: &mut Pipe<FakeEndpoints>, r: &mut Rig) -> bool {
    p.receive(|bytes, sink| {
        let (n, held) = on_pipe(&mut r.server, bytes, &mut r.bus, sink);
        r.store.report_held(held.clone());
        (n, held)
    })
}

// --- endpoint 0 --------------------------------------------------------------

#[test]
fn a_descriptor_longer_than_a_packet_goes_out_in_chunks_on_alternating_toggles() {
    let (mut p, ep) = enumerated(true);
    ep.event(setup(0xC0, 0x20, 0, 7, 0xFFFF));
    let mut sends = Vec::new();
    p.poll();
    loop {
        let ops = ep.log();
        ep.clear();
        if ops.contains(&EpOp::Ep0ExpectStatus) {
            break;
        }
        for op in ops {
            if let EpOp::Ep0Send { bytes, data1 } = op {
                sends.push((bytes.len(), data1));
            }
        }
        ep.event(EP0_IN);
        p.poll();
    }
    assert_eq!(sends, [(64, true), (64, false), (34, true)]);
}

#[test]
fn a_descriptor_is_cut_to_the_requested_length() {
    let (mut p, ep) = enumerated(true);
    let whole = control_read(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 0xFFFF));
    assert_eq!(whole.len(), 162);
    let cut = control_read(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 100));
    assert_eq!(cut, whole[..100]);
    let one = control_read(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 64));
    assert_eq!(one, whole[..64], "a cut on a packet edge sends no zlp");
}

/// A data stage shorter than wLength that ends on a full packet ends with a
/// zero-length packet (USB 2.0 sec 8.5.3.2): a 64-byte string descriptor,
/// read with the wLength hosts use for strings.
#[test]
fn a_descriptor_ending_on_a_full_packet_ends_with_a_zlp() {
    for (product, len) in [
        ("osc-adapter-for-my-own-board-v1", 64),
        (
            "osc-adapter-for-my-own-board-v1-osc-adapter-for-my-own-board-v2",
            128,
        ),
    ] {
        let ep = FakeEndpoints::new(true);
        let identity = Identity {
            product,
            serial: &UID,
            max_power_ma: 100,
        };
        let mut p = Pipe::new(ep.clone(), &identity);
        step(&mut p, &ep, UsbEvent::BusReset);
        let lens = |packets: Vec<Vec<u8>>| packets.iter().map(Vec::len).collect::<Vec<_>>();
        let mut want = vec![64; len / 64];
        assert_eq!(
            lens(control_read_packets(
                &mut p,
                &ep,
                get_descriptor(3, 2, len as u16)
            )),
            want,
            "the whole wLength: no zlp"
        );
        want.push(0);
        assert_eq!(
            lens(control_read_packets(&mut p, &ep, get_descriptor(3, 2, 255))),
            want
        );
    }
}

#[test]
fn the_descriptors_name_the_device_and_its_bulk_packet_size() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = pipe(hs);
        step(&mut p, &ep, UsbEvent::BusReset);
        let dev = control_read(&mut p, &ep, get_descriptor(1, 0, 18));
        assert_eq!(dev.len(), 18);
        assert_eq!(u16::from_le_bytes([dev[8], dev[9]]), VID);
        assert_eq!(u16::from_le_bytes([dev[10], dev[11]]), PID);
        let config = control_read(&mut p, &ep, get_descriptor(2, 0, 255));
        assert_eq!(config.len(), 32);
        for ep_desc in [&config[18..25], &config[25..32]] {
            assert_eq!(u16::from_le_bytes([ep_desc[4], ep_desc[5]]) as usize, mps);
        }
        let serial = control_read(&mut p, &ep, get_descriptor(3, 3, 255));
        let text: Vec<u8> = serial[2..].iter().step_by(2).copied().collect();
        assert_eq!(text, b"0123456789abcdefdeadbeef");
        let product = control_read(&mut p, &ep, get_descriptor(3, 2, 255));
        assert_eq!(product[0] as usize, product.len());
        assert_eq!(&product[2..6], [b'o', 0, b's', 0]);
    }
}

#[test]
fn the_serial_number_is_its_bytes_in_hex() {
    let ep = FakeEndpoints::new(false);
    let identity = Identity {
        product: "osc-test",
        serial: &[0xE6, 0x61, 0x38, 0x52, 0x83, 0x07, 0x5A, 0x2C],
        max_power_ma: 100,
    };
    let mut p = Pipe::new(ep.clone(), &identity);
    step(&mut p, &ep, UsbEvent::BusReset);
    let serial = control_read(&mut p, &ep, get_descriptor(3, 3, 255));
    assert_eq!(serial[..2], [34, 3]);
    let text: Vec<u8> = serial[2..].iter().step_by(2).copied().collect();
    assert_eq!(text, b"e661385283075a2c");
}

#[test]
fn a_serial_number_of_serial_max_bytes_is_taken_whole() {
    let ep = FakeEndpoints::new(false);
    let identity = Identity {
        product: "osc-test",
        serial: &[0xAB; SERIAL_MAX],
        max_power_ma: 100,
    };
    let mut p = Pipe::new(ep.clone(), &identity);
    step(&mut p, &ep, UsbEvent::BusReset);
    let serial = control_read(&mut p, &ep, get_descriptor(3, 3, 255));
    assert_eq!(serial[..2], [2 + 4 * SERIAL_MAX as u8, 3]);
    let text: Vec<u8> = serial[2..].iter().step_by(2).copied().collect();
    assert_eq!(text, b"ab".repeat(SERIAL_MAX));
}

#[test]
#[should_panic(expected = "a serial number past SERIAL_MAX")]
fn a_serial_number_past_serial_max_is_refused() {
    let identity = Identity {
        product: "osc-test",
        serial: &[0; SERIAL_MAX + 1],
        max_power_ma: 100,
    };
    let _ = Pipe::<FakeEndpoints>::new(FakeEndpoints::new(false), &identity);
}

/// A pipe at full speed for `product`, after the bus reset.
fn pipe_for(product: &'static str) -> (Pipe<FakeEndpoints>, FakeEndpoints) {
    let ep = FakeEndpoints::new(false);
    let identity = Identity {
        product,
        serial: &UID,
        max_power_ma: 100,
    };
    let mut p = Pipe::new(ep.clone(), &identity);
    step(&mut p, &ep, UsbEvent::BusReset);
    (p, ep)
}

#[test]
fn the_product_string_is_utf16() {
    const PRODUCT: &str = "caf\u{e9} \u{1F6E0}";
    let (mut p, ep) = pipe_for(PRODUCT);
    let product = control_read(&mut p, &ep, get_descriptor(3, 2, 255));
    assert_eq!(product[..2], [product.len() as u8, 3]);
    let units: Vec<u16> = product[2..]
        .chunks(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect();
    assert_eq!(units, PRODUCT.encode_utf16().collect::<Vec<_>>());
}

#[test]
fn a_product_string_of_one_whole_descriptor_is_taken() {
    const LONGEST: &str = "abcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuv";
    assert_eq!(LONGEST.len(), 126);
    let (mut p, ep) = pipe_for(LONGEST);
    let product = control_read(&mut p, &ep, get_descriptor(3, 2, 255));
    assert_eq!((product.len(), product[0]), (254, 254));
}

#[test]
#[should_panic(expected = "a product string past one string descriptor")]
fn a_product_string_past_one_descriptor_is_refused() {
    let _ = pipe_for(
        "abcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvw",
    );
}

#[test]
fn the_power_draw_rounds_up_to_whole_units_of_2_ma() {
    let ep = FakeEndpoints::new(false);
    let identity = Identity {
        product: "osc-test",
        serial: &UID,
        max_power_ma: 101,
    };
    let mut p = Pipe::new(ep.clone(), &identity);
    step(&mut p, &ep, UsbEvent::BusReset);
    let config = control_read(&mut p, &ep, get_descriptor(2, 0, 255));
    assert_eq!(config[8], 51, "bMaxPower");
}

#[test]
fn an_empty_serial_number_announces_no_serial_string() {
    let ep = FakeEndpoints::new(false);
    let identity = Identity {
        product: "osc-test",
        serial: &[],
        max_power_ma: 100,
    };
    let mut p = Pipe::new(ep.clone(), &identity);
    step(&mut p, &ep, UsbEvent::BusReset);
    let dev = control_read(&mut p, &ep, get_descriptor(1, 0, 18));
    assert_eq!(dev[16], 0, "iSerialNumber");
    assert!(step(&mut p, &ep, get_descriptor(3, 3, 255)).contains(&EpOp::Ep0Stall));
}

#[test]
fn a_full_speed_only_controller_stalls_the_qualifier() {
    let ep = FakeEndpoints::<false>::new(false);
    let identity = Identity {
        product: "osc-test",
        serial: &UID,
        max_power_ma: 500,
    };
    let mut p = Pipe::new(ep.clone(), &identity);
    for event in [UsbEvent::BusReset, get_descriptor(6, 0, 10)] {
        ep.clear();
        ep.event(event);
        p.poll();
    }
    assert!(ep.log().contains(&EpOp::Ep0Stall));
}

#[test]
fn the_other_speed_configuration_is_the_configuration_at_the_other_speed() {
    for (hs, mps) in SPEEDS {
        let other = if mps == 512 { 64 } else { 512 };
        let (mut p, ep) = pipe(hs);
        step(&mut p, &ep, UsbEvent::BusReset);
        let mut config = control_read(&mut p, &ep, get_descriptor(2, 0, 255));
        let other_speed = control_read(&mut p, &ep, get_descriptor(7, 0, 255));
        assert_eq!(other_speed.len(), 32);
        assert_eq!(other_speed[1], 7, "bDescriptorType");
        for ep_desc in [&other_speed[18..25], &other_speed[25..32]] {
            assert_eq!(u16::from_le_bytes([ep_desc[4], ep_desc[5]]) as usize, other);
        }
        config[1] = 7;
        for at in [22, 29] {
            config[at..at + 2].copy_from_slice(&(other as u16).to_le_bytes());
        }
        assert_eq!(other_speed, config);
    }
}

#[test]
fn a_full_speed_only_controller_stalls_the_other_speed_configuration() {
    let ep = FakeEndpoints::<false>::new(false);
    let identity = Identity {
        product: "osc-test",
        serial: &UID,
        max_power_ma: 500,
    };
    let mut p = Pipe::new(ep.clone(), &identity);
    for event in [UsbEvent::BusReset, get_descriptor(7, 0, 255)] {
        ep.clear();
        ep.event(event);
        p.poll();
    }
    assert!(ep.log().contains(&EpOp::Ep0Stall));
}

#[test]
fn set_address_takes_effect_after_the_status_stage() {
    let (mut p, ep) = pipe(true);
    step(&mut p, &ep, UsbEvent::BusReset);
    let ops = step(&mut p, &ep, setup(0x00, 5, 0x2A, 0, 0));
    let set = setup(0x00, 5, 0x2A, 0, 0);
    assert_eq!(
        ops,
        [
            EpOp::Ep0OutNak,
            EpOp::Ep0InNak,
            EpOp::SetAddress(0x2A),
            EpOp::Ep0Send {
                bytes: vec![],
                data1: true
            },
            EpOp::Finish(set),
        ]
    );
    assert_eq!(ep.address(), 0, "the old address answers the status stage");
    let ops = step(&mut p, &ep, EP0_IN);
    assert_eq!(ops, [EpOp::Ep0InNak, EpOp::Finish(EP0_IN)]);
    assert_eq!(ep.address(), 0x2A);
    let ops = control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
    assert!(!ops.iter().any(|op| matches!(op, EpOp::SetAddress(_))));
    assert_eq!(ep.address(), 0x2A);
}

#[test]
fn a_setup_ahead_of_the_status_stage_keeps_the_old_address() {
    let (mut p, ep) = pipe(true);
    step(&mut p, &ep, UsbEvent::BusReset);
    step(&mut p, &ep, setup(0x00, 5, 0x2A, 0, 0));
    let status = control_read(&mut p, &ep, setup(0x80, 0, 0, 0, 2));
    assert_eq!(status, [0, 0]);
    control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
    assert_eq!(ep.address(), 0);
}

#[test]
fn a_bus_reset_returns_to_address_0_and_parks_the_bulk_pair() {
    let (mut p, ep) = enumerated(true);
    assert_eq!(ep.address(), 9);
    let ops = step(&mut p, &ep, UsbEvent::BusReset);
    assert_eq!(
        ops,
        [
            EpOp::Ep0Reset,
            EpOp::CloseBulk,
            EpOp::Finish(UsbEvent::BusReset),
        ]
    );
    assert_eq!(ep.address(), 0);
}

#[test]
fn an_unknown_request_stalls_endpoint_0() {
    let (mut p, ep) = enumerated(true);
    let odd = setup(0x40, 0x55, 0, 0, 0);
    let ops = step(&mut p, &ep, odd);
    assert_eq!(
        ops,
        [
            EpOp::Ep0OutNak,
            EpOp::Ep0InNak,
            EpOp::Ep0Stall,
            EpOp::Finish(odd)
        ]
    );
    for unknown in [
        get_descriptor(8, 0, 64),
        get_descriptor(3, 5, 64),
        setup(0x00, 9, 2, 0, 0),
    ] {
        assert!(step(&mut p, &ep, unknown).contains(&EpOp::Ep0Stall));
    }
    let next = control_read(&mut p, &ep, setup(0x80, 0, 0, 0, 2));
    assert_eq!(next, [0, 0], "the next SETUP is answered");
}

#[test]
fn a_no_data_request_with_a_nonzero_wlength_stalls_and_changes_nothing() {
    let (mut p, ep) = enumerated(true);
    let set_address = setup(0x00, 5, 0x2A, 0, 1);
    assert_eq!(
        step(&mut p, &ep, set_address),
        [
            EpOp::Ep0OutNak,
            EpOp::Ep0InNak,
            EpOp::Ep0Stall,
            EpOp::Finish(set_address)
        ]
    );
    assert_eq!(
        step(&mut p, &ep, EP0_IN),
        [EpOp::Finish(EP0_IN)],
        "no status stage, no address applied"
    );
    for other in [
        setup(0x00, 9, 0, 0, 1),
        setup(0x01, 11, 0, 0, 1),
        setup(0x02, 1, 0, 0x81, 1),
        setup(0x41, OPEN_SESSION, 0, 0, 1),
    ] {
        assert_eq!(
            step(&mut p, &ep, other),
            [
                EpOp::Ep0OutNak,
                EpOp::Ep0InNak,
                EpOp::Ep0Stall,
                EpOp::Finish(other)
            ]
        );
    }
    assert!(!p.take_new_session());
    assert!(ep.bulk_open());
    assert_eq!(control_read(&mut p, &ep, setup(0x80, 8, 0, 0, 1)), [1]);
}

#[test]
fn open_session_stalls_before_the_device_is_configured() {
    let (mut p, ep) = pipe(true);
    step(&mut p, &ep, UsbEvent::BusReset);
    assert!(p.take_new_session());
    let ops = step(&mut p, &ep, setup(0x41, OPEN_SESSION, 0, 0, 0));
    assert!(ops.contains(&EpOp::Ep0Stall));
    assert!(!p.take_new_session());
}

#[test]
fn open_session_stalls_for_a_windex_other_than_0() {
    let (mut p, ep) = enumerated(true);
    let ops = step(&mut p, &ep, setup(0x41, OPEN_SESSION, 0, 1, 0));
    assert!(ops.contains(&EpOp::Ep0Stall), "adapter-protocol sec 11.3");
    assert!(!p.take_new_session());
}

#[test]
fn a_setup_in_the_middle_of_a_transfer_starts_over() {
    let (mut p, ep) = enumerated(true);
    step(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 0xFFFF));
    step(&mut p, &ep, EP0_IN);
    let status = control_read(&mut p, &ep, setup(0x80, 0, 0, 0, 2));
    assert_eq!(status, [0, 0], "one chunk on DATA1, then the status stage");
    let ops = step(&mut p, &ep, EP0_IN);
    assert_eq!(ops, [EpOp::Finish(EP0_IN)], "the old transfer is gone");
}

/// An endpoint 0 IN completion set beside a new SETUP ends the transfer the
/// SETUP aborts: no chunk of the old transfer is armed, and the new request
/// is answered.
#[test]
fn an_ep0_completion_latched_beside_a_setup_arms_nothing_of_the_old_transfer() {
    let (mut p, ep) = enumerated(true);
    let first = step(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 0xFFFF));
    assert!(first.iter().any(|op| matches!(op, EpOp::Ep0Send { .. })));
    ep.latch_with_next_event();
    ep.event(EP0_IN);
    ep.clear();
    ep.event(setup(0x80, 0, 0, 0, 2));
    p.poll();
    let ops = ep.log();
    let sends: Vec<&EpOp> = ops
        .iter()
        .filter(|op| matches!(op, EpOp::Ep0Send { .. }))
        .collect();
    assert_eq!(
        sends,
        [&EpOp::Ep0Send {
            bytes: vec![0, 0],
            data1: true
        }],
        "{ops:?}"
    );
    assert!(step(&mut p, &ep, EP0_IN).contains(&EpOp::Ep0ExpectStatus));
}

#[test]
fn get_configuration_reports_the_configuration() {
    let (mut p, ep) = pipe(true);
    step(&mut p, &ep, UsbEvent::BusReset);
    assert_eq!(control_read(&mut p, &ep, setup(0x80, 8, 0, 0, 1)), [0]);
    control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
    assert_eq!(control_read(&mut p, &ep, setup(0x80, 8, 0, 0, 1)), [1]);
    control_write(&mut p, &ep, setup(0x00, 9, 0, 0, 0));
    assert_eq!(control_read(&mut p, &ep, setup(0x80, 8, 0, 0, 1)), [0]);
}

// --- sessions and toggles ------------------------------------------------------

/// Moves both bulk toggles to DATA1: one OUT packet received, one IN
/// packet sent.
fn toggles_at_data1(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) {
    ep.host_out(&request(1, 5), true);
    p.poll();
    assert_eq!(take_out(p, ep), Some(request(1, 5)));
    assert_eq!(send(p, ep, &[1]), [(vec![1], false)]);
}

#[test]
fn a_bus_reset_opens_a_session() {
    let (mut p, ep) = enumerated(true);
    assert!(!p.take_new_session());
    step(&mut p, &ep, UsbEvent::BusReset);
    assert!(p.take_new_session());
    assert!(!p.take_new_session(), "once");
}

#[test]
fn set_configuration_opens_a_session_and_resets_both_toggles() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        toggles_at_data1(&mut p, &ep);
        let ops = control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
        assert!(ops.contains(&EpOp::OpenBulk(mps)));
        assert!(p.take_new_session());
        assert_eq!(send(&mut p, &ep, &[2]), [(vec![2], false)], "IN on DATA0");
        ep.clear();
        ep.host_out(&request(2, 5), true);
        p.poll();
        assert_eq!(parked_on(&ep), Some(true), "OUT took DATA0");
    }
}

#[test]
fn set_configuration_0_closes_the_bulk_pair_and_1_reopens_it_on_data0() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        toggles_at_data1(&mut p, &ep);
        arm(&mut p, &[3; 20]);
        let ops = control_write(&mut p, &ep, setup(0x00, 9, 0, 0, 0));
        assert!(ops.contains(&EpOp::CloseBulk), "{ops:?}");
        assert!(!ep.bulk_open());
        assert!(!ep.in_armed(), "the IN packet in flight is dropped");
        assert!(!ep.out_accepting());
        assert!(p.take_new_session(), "the session ends with the pair");
        queue(&mut p, &[4]);
        assert!(!p.can_send(), "nothing is sent on a closed pair");

        let ops = control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
        assert!(ops.contains(&EpOp::OpenBulk(mps)));
        assert!(ep.bulk_open());
        assert!(p.take_new_session());
        assert_eq!(
            send(&mut p, &ep, &[2]),
            [(vec![2], false)],
            "IN on DATA0, no record of the closed session"
        );
        ep.clear();
        assert!(ep.host_out_on(&request(2, 5), false), "OUT takes DATA0");
        p.poll();
        assert_eq!(take_out(&mut p, &ep), Some(request(2, 5)));
    }
}

#[test]
fn open_session_opens_a_session_and_keeps_both_toggles() {
    let (mut p, ep) = enumerated(true);
    toggles_at_data1(&mut p, &ep);
    ep.host_out(&request(2, 5), true);
    p.poll();
    take_out(&mut p, &ep);
    // An IN packet armed on DATA1 and never taken, an OUT packet taken on
    // DATA0 and never read.
    arm(&mut p, &[3; 20]);
    ep.host_out(&request(3, 5), true);
    p.poll();
    let ops = control_write(&mut p, &ep, setup(0x41, OPEN_SESSION, 0, 0, 0));
    assert_eq!(
        ops[..3],
        [EpOp::Ep0OutNak, EpOp::Ep0InNak, EpOp::InNak],
        "the IN packet in flight is dropped"
    );
    assert!(
        ops.contains(&EpOp::OutAccept { offset: 0 }),
        "the unread OUT packet is dropped, the endpoint back at the base"
    );
    assert!(!ops.iter().any(|op| matches!(op, EpOp::OpenBulk(_))));
    assert!(p.take_new_session());
    assert_eq!(take_out(&mut p, &ep), None, "the old packet is gone");
    assert_eq!(
        send(&mut p, &ep, &[4]),
        [(vec![4], true)],
        "the unacked IN never advanced the toggle"
    );
    ep.clear();
    ep.host_out(&request(4, 5), true);
    p.poll();
    assert_eq!(
        parked_on(&ep),
        Some(false),
        "OUT took DATA1, the toggle after the dropped packet's"
    );
}

#[test]
fn a_receive_that_claims_more_than_it_was_offered_takes_what_was_offered() {
    let (mut p, ep) = enumerated(true);
    ep.host_out(&request(1, 10), true);
    p.poll();
    assert!(p.receive(|bytes, _| (bytes.len() + 100, None)));
    let next = request(2, 12);
    ep.host_out(&next, true);
    p.poll();
    assert_eq!(take_out(&mut p, &ep), Some(next));
}

#[test]
fn a_duplicate_out_packet_is_ignored() {
    let (mut p, ep) = enumerated(true);
    let dup = UsbEvent::OutComplete {
        ep: 1,
        len: 1,
        toggle_ok: false,
    };
    ep.host_out(&[0x11], false);
    p.poll();
    assert_eq!(
        ep.log(),
        [EpOp::Finish(dup)],
        "stays ACK-armed on its toggle"
    );
    assert_eq!(take_out(&mut p, &ep), None, "a duplicate delivered");
    ep.clear();
    ep.host_out(&request(1, 5), true);
    p.poll();
    assert_eq!(
        ep.log()[0],
        EpOp::OutPark {
            offset: 8,
            data1: true
        },
        "written over the duplicate, parked behind it"
    );
    assert_eq!(take_out(&mut p, &ep), Some(request(1, 5)));
}

#[test]
fn clear_feature_resets_the_named_toggle() {
    let (mut p, ep) = enumerated(true);
    toggles_at_data1(&mut p, &ep);
    control_write(&mut p, &ep, setup(0x02, 1, 0, 0x81, 0));
    assert_eq!(
        send(&mut p, &ep, &[5]),
        [(vec![5], false)],
        "IN back on DATA0"
    );
    ep.clear();
    ep.host_out(&request(1, 5), true);
    p.poll();
    assert_eq!(parked_on(&ep), Some(false), "OUT untouched, it took DATA1");
    take_out(&mut p, &ep);

    control_write(&mut p, &ep, setup(0x02, 1, 0, 0x01, 0));
    ep.clear();
    ep.host_out(&request(2, 5), true);
    p.poll();
    assert_eq!(parked_on(&ep), Some(true), "OUT back on DATA0");
    assert_eq!(send(&mut p, &ep, &[6]), [(vec![6], true)], "IN untouched");
}

/// The host's toggle and the register's both go back to DATA0, so after an
/// odd number of packets no packet is taken for a retry.
#[test]
fn clear_halt_on_the_out_endpoint_resets_the_register_toggle_too() {
    let (mut p, ep) = enumerated(true);
    assert!(ep.host_out_on(&request(1, 5), false));
    p.poll();
    assert_eq!(take_out(&mut p, &ep), Some(request(1, 5)));
    let ops = control_write(&mut p, &ep, setup(0x02, 1, 0, 0x01, 0));
    assert!(ops.contains(&EpOp::OutResetToggle), "{ops:?}");
    let mut host_tog = false;
    for seq in 2..10u16 {
        assert!(
            ep.host_out_on(&request(seq, 5), host_tog),
            "request {seq} taken for a retry"
        );
        host_tog = !host_tog;
        p.poll();
        assert_eq!(take_out(&mut p, &ep), Some(request(seq, 5)));
    }
}

/// A packet armed when the host clears the halt goes out on DATA0, the
/// toggle the host now expects, and the next one on DATA1.
#[test]
fn clear_halt_on_the_in_endpoint_moves_an_armed_packet_to_data0() {
    let (mut p, ep) = enumerated(true);
    toggles_at_data1(&mut p, &ep);
    arm(&mut p, &[7]);
    let ops = control_write(&mut p, &ep, setup(0x02, 1, 0, 0x81, 0));
    assert!(ops.contains(&EpOp::InResetToggle), "{ops:?}");
    host_takes(&mut p, &ep);
    assert_eq!(send(&mut p, &ep, &[8]), [(vec![8], true)]);
    let toggles = ep.host_in_toggles();
    assert_eq!(toggles[toggles.len() - 2..], [false, true]);
}

/// A no-data control request whose SETUP flag is set beside a transfer
/// flag: the transfer is served, the SETUP on the next poll, then the status
/// stage. Returns the calls of the first two polls.
fn control_write_beside(
    p: &mut Pipe<FakeEndpoints>,
    ep: &FakeEndpoints,
    setup: UsbEvent,
) -> Vec<EpOp> {
    ep.clear();
    ep.event(setup);
    p.poll();
    p.poll();
    let ops = ep.log();
    assert!(
        ops.contains(&EpOp::Ep0Send {
            bytes: vec![],
            data1: true
        }),
        "{ops:?}"
    );
    step(p, ep, EP0_IN);
    ops
}

/// GET_STATUS whose SETUP flag is set beside a transfer flag: the
/// transfer is served, the SETUP on the next poll, then the stages.
fn get_status_beside(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) {
    ep.clear();
    ep.event(setup(0x80, 0, 0, 0, 2));
    p.poll();
    p.poll();
    let ops = ep.log();
    assert!(
        ops.contains(&EpOp::Ep0Send {
            bytes: vec![0, 0],
            data1: true
        }),
        "{ops:?}"
    );
    assert!(step(p, ep, EP0_IN).contains(&EpOp::Ep0ExpectStatus));
    step(p, ep, EP0_OUT);
}

#[test]
fn an_in_completion_set_beside_open_session_moves_the_toggle() {
    let (mut p, ep) = enumerated(true);
    arm(&mut p, &[0xA1; 10]);
    ep.latch_with_next_event();
    ep.event(EP1_IN);
    let ops = control_write_beside(&mut p, &ep, setup(0x41, OPEN_SESSION, 0, 0, 0));
    let finished: Vec<&EpOp> = ops
        .iter()
        .filter(|op| matches!(op, EpOp::Finish(_)))
        .collect();
    assert!(
        matches!(
            finished[..],
            [EpOp::Finish(EP1_IN), EpOp::Finish(UsbEvent::Setup(_))]
        ),
        "the completion first, the SETUP after: {finished:?}"
    );
    assert!(p.take_new_session());
    assert_eq!(
        send(&mut p, &ep, &[0xB2; 10]),
        [(vec![0xB2; 10], true)],
        "the host took DATA0, so the new session starts on DATA1"
    );
}

#[test]
fn an_in_completion_set_beside_another_setup_frees_the_endpoint() {
    let (mut p, ep) = enumerated(true);
    arm(&mut p, &[0xA1; 10]);
    ep.latch_with_next_event();
    ep.event(EP1_IN);
    get_status_beside(&mut p, &ep);
    assert!(!ep.in_armed());
    assert_eq!(send(&mut p, &ep, &[0xB2; 10]), [(vec![0xB2; 10], true)]);
}

#[test]
fn an_out_completion_set_beside_a_setup_is_taken() {
    let (mut p, ep) = enumerated(true);
    ep.latch_with_next_event();
    ep.host_out(&request(1, 5), true);
    get_status_beside(&mut p, &ep);
    assert_eq!(take_out(&mut p, &ep), Some(request(1, 5)));
    assert!(ep.host_out_on(&request(2, 5), true), "the toggles agree");
    p.poll();
    assert_eq!(take_out(&mut p, &ep), Some(request(2, 5)));
}

/// The last request of a session, whose OUT completion is set beside the
/// event that opens the next session (`open_a_session`'s `how`). Returns
/// the seqs answered in the new session, which sends one GET_INFO.
fn answered_after_an_opener_beside_a_packet(how: usize) -> Vec<u16> {
    let (mut p, ep) = enumerated(true);
    let mut r = rig_on(ep.store());
    host_sends(&mut p, &ep, &mut r, &request(1, 5));
    drain(&mut p, &ep);
    let before = answered(&ep).len();
    ep.latch_with_next_event();
    ep.host_out(&request(2, 5), true);
    match how {
        0 => {
            // The bus reset is served first, the packet on the next poll.
            step(&mut p, &ep, UsbEvent::BusReset);
            p.poll();
            control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
        }
        1 => {
            control_write_beside(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
        }
        _ => {
            control_write_beside(&mut p, &ep, setup(0x41, OPEN_SESSION, 0, 0, 0));
        }
    }
    assert!(p.take_new_session());
    r.reset_session();
    serve(&mut p, &mut r);
    drain(&mut p, &ep);
    host_sends(&mut p, &ep, &mut r, &request(3, 5));
    drain(&mut p, &ep);
    answered(&ep)[before..].to_vec()
}

#[test]
fn an_out_packet_latched_beside_open_session_is_not_answered_in_the_new_session() {
    assert_eq!(answered_after_an_opener_beside_a_packet(2), [3]);
}

#[test]
fn an_out_packet_latched_beside_set_configuration_is_not_answered_in_the_new_session() {
    assert_eq!(answered_after_an_opener_beside_a_packet(1), [3]);
}

#[test]
fn an_out_packet_latched_beside_a_bus_reset_is_not_answered_in_the_new_session() {
    assert_eq!(answered_after_an_opener_beside_a_packet(0), [3]);
}

// --- the IN queue ----------------------------------------------------------

#[test]
fn a_burst_ending_on_a_full_packet_is_closed_by_a_zlp() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        queue(&mut p, &vec![9; mps - 5]);
        queue(&mut p, &[8; 5]);
        let packets = drain(&mut p, &ep);
        assert_eq!(packets.len(), 2, "mps {mps}");
        assert_eq!(packets[0].0.len(), mps);
        assert_eq!(packets[1], (vec![], true), "the zlp, on the next toggle");

        queue(&mut p, &vec![7; 2 * mps + 1]);
        let lens: Vec<usize> = drain(&mut p, &ep).iter().map(|(b, _)| b.len()).collect();
        assert_eq!(lens, [mps, mps, 1], "a short end owes no zlp");
    }
}

#[test]
fn send_packet_sends_only_a_packet_that_is_due() {
    let (mut p, ep) = enumerated(true);
    assert!(!p.send_packet(), "nothing queued");
    queue(&mut p, &[0xA5; 10]);
    assert!(p.send_packet());
    assert!(!p.send_packet(), "the endpoint is busy");
    assert_eq!(
        ep.in_packets(),
        [(vec![0xA5; 10], false)],
        "one packet armed"
    );
}

#[test]
fn a_zlp_is_owed_only_once_the_queue_is_drained() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        queue(&mut p, &vec![1; mps]);
        p.send_packet();
        queue(&mut p, &[2; 3]);
        ep.event(EP1_IN);
        p.poll();
        let packets = drain(&mut p, &ep);
        assert_eq!(packets, [(vec![2; 3], true)], "mps {mps}");
    }
}

#[test]
fn records_leave_in_order_across_the_queue_wrap() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut sent = Vec::new();
        let mut got = Vec::new();
        let mut toggle = false;
        for i in 0..60u32 {
            let len = 37 + (i as usize * 53) % 290;
            let record: Vec<u8> = (0..len).map(|j| (i as usize * 7 + j) as u8).collect();
            queue(&mut p, &record);
            sent.extend_from_slice(&record);
            if i % 3 == 2 {
                for (bytes, data1) in drain(&mut p, &ep) {
                    assert!(bytes.len() <= mps);
                    assert_eq!(data1, toggle, "the toggles alternate");
                    toggle = !toggle;
                    got.extend_from_slice(&bytes);
                }
            }
        }
        for (bytes, _) in drain(&mut p, &ep) {
            got.extend_from_slice(&bytes);
        }
        assert!(sent.len() > 2 * IN_QUEUE_LEN, "the ring wraps");
        assert_eq!(got, sent, "mps {mps}");
    }
}

#[test]
fn an_out_packet_stays_parked_while_the_sink_is_full() {
    let (mut p, ep) = enumerated(true);
    let two = [request(1, 5), request(2, 9)].concat();
    ep.host_out(&two, true);
    p.poll();
    while try_queue(&mut p, &[0xEE; MAX_RESPONSE]) {}
    ep.clear();
    assert!(!p.receive(|_, _| (0, None)), "nothing taken");
    assert!(p.receive(|bytes, _| {
        assert_eq!(ep.store().read(bytes), two);
        (5, None)
    }));
    assert!(ep.log().is_empty(), "the endpoint stays parked");
    let mut got = Vec::new();
    assert!(p.receive(|bytes, _| {
        let n = bytes.len();
        got = ep.store().read(bytes);
        (n, None)
    }));
    assert_eq!(got, request(2, 9), "the rest offered again, in place");
    assert_eq!(ep.log(), [EpOp::OutAccept { offset: 0 }]);
    assert!(!p.receive(|_, _| panic!("no packet waits")));
}

// --- the request buffer -------------------------------------------------------

/// Sends `bytes` as one OUT packet, and the server takes the requests in
/// it, the host reading records whenever the queue is full.
fn host_sends(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, r: &mut Rig, bytes: &[u8]) {
    ep.host_out(bytes, true);
    p.poll();
    while take_pending(p, r) {
        assert!(p.can_send(), "a full queue has records to send");
        p.send_packet();
        host_takes(p, ep);
    }
}

/// A result of 0xEE bytes.
struct Fill(usize);

impl Encode for Fill {
    fn encode(&self, dst: &mut [u8]) -> Result<usize, EncodeError> {
        dst.get_mut(..self.0)
            .ok_or(EncodeError::DoesNotFit)?
            .fill(0xEE);
        Ok(self.0)
    }
}

/// A DONE of a whole slot on no request, to fill the queue with.
fn filler() -> Vec<u8> {
    let mut v = vec![0; MAX_RESPONSE];
    let n = response::done(&mut v, SEQ_NONE, kind::GET_INFO, &Fill(MAX_RESPONSE - 6)).unwrap();
    assert_eq!(n, MAX_RESPONSE);
    v
}

/// The DONE and ERROR records the host read, as their seqs in order,
/// fillers left out.
fn answered(ep: &FakeEndpoints) -> Vec<u16> {
    records(&ep.host_in().concat())
        .iter()
        .filter_map(|r| match Resp::parse(r) {
            Resp::Done { seq, .. } | Resp::Error { seq, .. } => (seq != SEQ_NONE).then_some(seq),
            other => panic!("{other:?}"),
        })
        .collect()
}

/// Cuts a record stream at its length fields.
fn records(stream: &[u8]) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut at = 0;
    while at < stream.len() {
        let len = 2 + u16::from_le_bytes([stream[at], stream[at + 1]]) as usize;
        out.push(stream[at..at + len].to_vec());
        at += len;
    }
    out
}

#[test]
fn full_packets_continue_a_record_in_place() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        // A request of 3.5 packets behind a small one: every packet but the
        // last ends inside it.
        let stream = [request(1, 9), request(2, MAX_REQUEST.min(mps * 7 / 2))].concat();
        ep.clear();
        for packet in stream.chunks(mps) {
            host_sends(&mut p, &ep, &mut r, packet);
        }
        let accepts: Vec<usize> = ep
            .log()
            .iter()
            .filter_map(|op| match op {
                EpOp::OutAccept { offset } => Some(*offset),
                _ => None,
            })
            .collect();
        let n = stream.len().div_ceil(mps);
        let mut want: Vec<usize> = (1..n).map(|i| i * mps).collect();
        want.push(0);
        assert_eq!(accepts, want, "each packet behind the last, mps {mps}");
        drain(&mut p, &ep);
        assert_eq!(answered(&ep), [1, 2]);
    }
}

#[test]
fn a_record_split_at_a_short_packet_is_made_contiguous() {
    for (hs, _) in SPEEDS {
        for cut in 1..40 {
            let (mut p, ep) = enumerated(hs);
            let mut r = rig_on(ep.store());
            let stream = [request(1, 7), request(2, 40)].concat();
            ep.clear();
            host_sends(&mut p, &ep, &mut r, &stream[..cut]);
            // The fake refuses an address the request start is not right
            // ahead of.
            assert!(ep.out_accepting(), "cut {cut}");
            host_sends(&mut p, &ep, &mut r, &stream[cut..]);
            drain(&mut p, &ep);
            assert_eq!(answered(&ep), [1, 2], "cut {cut}");
        }
    }
}

#[test]
fn a_record_start_with_no_packet_of_room_behind_it_moves_to_the_base() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        // Requests just longer than a packet: no packet ends on a request
        // until long past the buffer's end.
        let size = (mps + 1).min(MAX_REQUEST - 3);
        let count = 2 * REQUEST_BUFFER_LEN / size;
        let stream: Vec<u8> = (0..count as u16)
            .flat_map(|seq| request(seq, size))
            .collect();
        ep.clear();
        let mut sent = 0;
        let mut back = 0;
        while sent < stream.len() {
            let n = mps.min(stream.len() - sent);
            host_sends(&mut p, &ep, &mut r, &stream[sent..sent + n]);
            sent += n;
            if ep.log().contains(&EpOp::OutPark {
                offset: 0,
                data1: false,
            }) || ep.log().contains(&EpOp::OutPark {
                offset: 0,
                data1: true,
            }) {
                back += 1;
            }
            ep.clear();
            drain(&mut p, &ep);
        }
        assert!(back >= 1, "mps {mps}");
        let seqs = answered(&ep);
        assert_eq!(seqs, (0..count as u16).collect::<Vec<_>>(), "mps {mps}");
    }
}

/// A packet the endpoint refuses, written where the parked endpoint points,
/// changes no byte in use. This covers the endpoint parked with nothing
/// moving. Three windows rely instead on the controller not writing a
/// refused packet, which the manual does not state and a CH32V305 was
/// seen to keep to (`Endpoints::out_park`). A
/// packet refused before its predecessor is served lands on the
/// predecessor. A request start moved to the base can lie under the parked
/// room until the accept
/// (`a_move_to_the_base_can_land_under_the_parked_room`), and a refused
/// packet written right before that accept overwrites it, which the fake's
/// check of the request start catches at both packet sizes. The accept
/// rewrites the address with no flag pending.
#[test]
fn bytes_behind_the_write_address_survive_a_refused_packet() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        while try_queue(&mut p, &filler()) {}
        // A whole request and the start of the next, both still in use
        // while the sink is full.
        let stream = [request(1, 9), request(2, 20)].concat();
        ep.host_out(&stream[..14], true);
        p.poll();
        // The fake refuses a park address whose room holds bytes in use;
        // the host's retry while the endpoint is on NAK goes there.
        ep.host_out_refused(&vec![0xFF; mps]);
        drain(&mut p, &ep);
        ep.clear();
        serve(&mut p, &mut r);
        ep.host_out(&stream[14..], true);
        p.poll();
        serve(&mut p, &mut r);
        ep.clear();
        drain(&mut p, &ep);
        assert_eq!(answered(&ep), [1, 2], "mps {mps}");
    }
}

/// Requests just longer than a full-speed packet, enough to run the buffer
/// to its end twice, so request starts move to the base. Returns the stream
/// and the request count.
fn straddling_requests(mps: usize) -> (Vec<u8>, usize) {
    let size = (mps + 1).min(MAX_REQUEST - 3);
    let count = 2 * REQUEST_BUFFER_LEN / size;
    let stream = (0..count as u16)
        .flat_map(|seq| request(seq, size))
        .collect();
    (stream, count)
}

/// Sends `stream` in full packets, the host reading every answer.
fn send_reading(
    p: &mut Pipe<FakeEndpoints>,
    ep: &FakeEndpoints,
    r: &mut Rig,
    stream: &[u8],
    mps: usize,
) {
    for packet in stream.chunks(mps) {
        host_sends(p, ep, r, packet);
        drain(p, ep);
    }
}

/// With the buffer run to its end the endpoint parks at the base, and the
/// start of a request then moves to the base under the parked room before
/// the accept points the endpoint behind it.
#[test]
fn a_move_to_the_base_can_land_under_the_parked_room() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        let (stream, count) = straddling_requests(mps);
        send_reading(&mut p, &ep, &mut r, &stream, mps);
        assert_eq!(answered(&ep), (0..count as u16).collect::<Vec<_>>());
        assert!(ep.park_over_partial() > 0, "mps {mps}");
    }
}

/// A refused packet written where the endpoint is parked, right before each
/// accept, changes no request while the request start stays in place or
/// moves up to a word.
#[test]
fn a_refused_packet_before_an_accept_is_harmless_without_a_move_to_the_base() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        ep.set_refuse_before_accept(true);
        let stream = [request(1, 9), request(2, MAX_REQUEST.min(mps * 7 / 2))].concat();
        for packet in stream.chunks(mps) {
            host_sends(&mut p, &ep, &mut r, packet);
        }
        drain(&mut p, &ep);
        assert_eq!(answered(&ep), [1, 2], "mps {mps}");
        for cut in 1..40 {
            let (mut p, ep) = enumerated(hs);
            let mut r = rig_on(ep.store());
            ep.set_refuse_before_accept(true);
            let stream = [request(1, 7), request(2, 40)].concat();
            host_sends(&mut p, &ep, &mut r, &stream[..cut]);
            host_sends(&mut p, &ep, &mut r, &stream[cut..]);
            drain(&mut p, &ep);
            assert_eq!(answered(&ep), [1, 2], "mps {mps} cut {cut}");
        }
    }
}

/// A frame of 255 bytes on the wire from the base of the buffer, then
/// requests of 300 bytes in full packets behind it, the host reading every
/// answer. Returns the frame's request and the packets the host could not
/// send while the frame held the bus.
fn frame_at_the_base(
    p: &mut Pipe<FakeEndpoints>,
    ep: &FakeEndpoints,
    r: &mut Rig,
    mps: usize,
) -> Vec<u8> {
    let (request, _) = noreply_write(1, &[0x3C; 250]);
    for packet in request.chunks(mps) {
        host_sends(p, ep, r, packet);
    }
    assert_eq!(ep.store().in_flight(), Some(HEADER - 1..request.len() + 2));
    let stream: Vec<u8> = (2..40).flat_map(|seq| request_of(seq, 300)).collect();
    let mut sent = 0;
    while ep.out_accepting() && sent < stream.len() {
        let n = mps.min(stream.len() - sent);
        host_sends(p, ep, r, &stream[sent..sent + n]);
        while p.can_send() {
            p.send_packet();
            host_takes(p, ep);
        }
        sent += n;
    }
    stream[sent..].to_vec()
}

fn request_of(seq: u16, len: usize) -> Vec<u8> {
    request(seq, len)
}

#[test]
fn out_parks_when_no_packet_fits() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        let rest = frame_at_the_base(&mut p, &ep, &mut r, mps);
        assert!(!rest.is_empty(), "the buffer ran to its end, mps {mps}");
        // Parked: every room left would reach the frame on the wire.
        for _ in 0..3 {
            serve(&mut p, &mut r);
            assert!(!ep.out_accepting(), "mps {mps}");
        }
        // TC: the frame is out, the OUT endpoint accepts again.
        r.wire.complete();
        r.bus.on_tx_complete();
        assert!(serve(&mut p, &mut r));
        assert!(ep.out_accepting());
        for packet in rest.chunks(mps) {
            host_sends(&mut p, &ep, &mut r, packet);
        }
        r.server.pump(&mut r.bus, &mut p.sink());
        drain(&mut p, &ep);
        let mut seqs = answered(&ep);
        seqs.sort();
        assert_eq!(seqs, (1..40).collect::<Vec<u16>>(), "mps {mps}");
    }
}

#[test]
fn a_new_session_never_writes_over_a_frame_taken_as_the_queue_filled() {
    let (mut p, ep) = enumerated(true);
    let mut r = rig_on(ep.store());
    // A frame request, then GET_INFOs behind it until the queue is full:
    // the server stops with the frame held and requests left.
    let (request, _) = noreply_write(1, &[0x77; 40]);
    let mut packet = request.clone();
    for seq in 2..100 {
        packet.extend_from_slice(&request_of(seq, 5));
    }
    // Room for a few answers only.
    for _ in 0..11 {
        assert!(try_queue(&mut p, &filler()));
    }
    ep.host_out(&packet[..512], true);
    p.poll();
    serve(&mut p, &mut r);
    assert!(ep.store().in_flight().is_some(), "the frame is on the wire");
    assert!(!p.out.drained(), "the queue filled first");
    // The fake refuses an OUT address over the frame on the wire, and the
    // release checks the frame's bytes unchanged.
    open_a_session(&mut p, &ep, 2);
    assert!(p.take_new_session());
    if ep.out_accepting() {
        ep.host_out(&request_of(200, 9), true);
        p.poll();
    }
    r.reset_session();
    drain(&mut p, &ep);
    serve(&mut p, &mut r);
    assert!(ep.out_accepting());
}

#[test]
fn the_wire_reads_the_request_unchanged_until_release() {
    for (hs, mps) in SPEEDS {
        for how in 0..3 {
            let (mut p, ep) = enumerated(hs);
            let mut r = rig_on(ep.store());
            frame_at_the_base(&mut p, &ep, &mut r, mps);
            // A new session drops the requests, not the frame: the endpoint
            // accepts right behind the frame, and a packet written there
            // leaves the frame's bytes as they were sent.
            open_a_session(&mut p, &ep, how);
            assert!(p.take_new_session());
            assert!(ep.out_accepting(), "session opener {how}");
            let request = request(77, 9);
            ep.host_out(&request, true);
            p.poll();
            r.reset_session();
            assert!(ep.store().in_flight().is_none(), "the cancel released it");
            serve(&mut p, &mut r);
            drain(&mut p, &ep);
            assert_eq!(answered(&ep).last(), Some(&77));
        }
    }
}

/// Makes the bus pace with a cancelled exchange, then sends a request whose
/// frame the bus holds until the quiet ends. Returns the frame.
fn a_paced_frame(
    p: &mut Pipe<FakeEndpoints>,
    ep: &FakeEndpoints,
    r: &mut Rig,
    data: &[u8],
) -> Vec<u8> {
    let (first, _) = noreply_write(1, &[0x11; 8]);
    host_sends(p, ep, r, &first);
    open_a_session(p, ep, 2);
    assert!(p.take_new_session());
    r.reset_session();
    serve(p, r);
    drain(p, ep);
    r.wire.clear();
    let (request, frame) = noreply_write(2, data);
    host_sends(p, ep, r, &request);
    assert!(r.bus.held().is_some(), "the frame is held");
    assert!(
        !r.wire.log().iter().any(|op| matches!(op, WireOp::Send(_))),
        "paced: not on the wire yet"
    );
    frame
}

#[test]
fn immediate_requests_are_taken_while_the_bus_holds_a_frame() {
    let count = if cfg!(miri) { 300 } else { 5000 };
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        let frame = a_paced_frame(&mut p, &ep, &mut r, &[0x3C; 8]);
        for n in 0..count {
            assert!(ep.out_accepting(), "mps {mps}: parked after {n} GET_INFO");
            host_sends(&mut p, &ep, &mut r, &req(kind::GET_INFO, 100 + n, &[]));
            drain(&mut p, &ep);
        }
        assert_eq!(answered(&ep), (100..100 + count).collect::<Vec<u16>>());
        // The quiet ends and the frame goes out as it was sealed.
        r.clock.advance(10_000_000);
        r.server.pump(&mut r.bus, &mut p.sink());
        let sends: Vec<Vec<u8>> = r
            .wire
            .log()
            .into_iter()
            .filter_map(|op| match op {
                WireOp::Send(b) => Some(b),
                _ => None,
            })
            .collect();
        assert_eq!(sends, [frame], "mps {mps}");
    }
}

/// A NOREPLY WRITE to servo 5 of `data` as an OSC_EXCHANGE request, and
/// the frame it puts on the bus behind the break.
fn noreply_write(seq: u16, data: &[u8]) -> (Vec<u8>, Vec<u8>) {
    let inst = Inst::instruction(Opcode::Write, Inst::FLAG_NOREPLY);
    let mut payload = [0u8; 256];
    let n = build::write(&mut payload, 0x0100, data).unwrap();
    let mut body = vec![5, inst.as_byte()];
    body.extend_from_slice(&payload[..n]);
    let mut frame = FrameBuf::<264>::new();
    frame.start(Id::new(5), inst);
    frame.payload_mut()[..n].copy_from_slice(&payload[..n]);
    let frame = frame.finish(n).unwrap().seal()[1..].to_vec();
    (req(kind::OSC_EXCHANGE, seq, &body), frame)
}

/// A WIRE_SEND of `data`, or a WIRE_BURST of it cut in frames, as a
/// request, with the frames it puts on the bus pushed to `frames`.
#[cfg(feature = "instrument")]
fn wire_request(seq: u16, data: &[u8], frames: &mut Vec<Vec<u8>>) -> Vec<u8> {
    if data.len().is_multiple_of(2) {
        frames.push(data.to_vec());
        return req(kind::WIRE_SEND, seq, data);
    }
    let mut body = Vec::new();
    for frame in data.chunks(1 + data.len() / 3) {
        body.push(frame.len() as u8);
        body.extend_from_slice(frame);
        frames.push(frame.to_vec());
    }
    req(kind::WIRE_BURST, seq, &body)
}

#[cfg(not(feature = "instrument"))]
fn wire_request(_: u16, _: &[u8], _: &mut Vec<Vec<u8>>) -> Vec<u8> {
    unreachable!("instrument kinds need the instrument feature")
}

/// Requests of every size the server takes, cut into packets anywhere, with
/// the queue, the host's reads and the bus each running at their own pace:
/// the bus sees exactly the frames requested, in order, and every request
/// is answered once, in order of arrival. The fake refuses an OUT address
/// off a word, one without a packet of room, one the start of a request is
/// not right ahead of, a park address over bytes in use, and any room over
/// the frame on the wire, whose bytes it checks unchanged until its TC.
#[test]
fn the_bus_sees_every_frame_requested_whatever_the_packets() {
    let (steps, seeds) = if cfg!(miri) {
        (800, &[7u32][..])
    } else {
        (20_000, &[7, 0x9E37_79B9, 0xC0FF_EE11][..])
    };
    for (hs, mps) in SPEEDS {
        for &seed in seeds {
            let (mut p, ep) = enumerated(hs);
            let mut r = rig_on(ep.store());
            let mut rng = XorShift(seed);
            // The host's bytes not yet sent, the frames it asked for, the
            // seqs in the order it sent them, the bus request it waits on.
            let mut unsent: Vec<u8> = Vec::new();
            let mut frames: Vec<Vec<u8>> = Vec::new();
            let mut sent: Vec<u16> = Vec::new();
            let mut bus_seq: Option<u16> = None;
            let mut seq = 0u16;
            // What the bus and the host saw.
            let mut wire: Vec<Vec<u8>> = Vec::new();
            let mut in_flight = false;
            let mut stream = Vec::new();
            let mut read = 0;
            let mut got: Vec<u16> = Vec::new();
            let mut bus_seqs: Vec<u16> = Vec::new();
            let (mut continued, mut at_base, mut waiting) = (0, 0, 0);
            let mut i = 0;
            while i < steps || got.len() < sent.len() {
                i += 1;
                assert!(i < 20 * steps, "the walk never settles");
                // Phases of long requests in full packets, which run the
                // buffer to its end with a request start left each time.
                let long = i / 1000 % 2 == 1;
                match rng.below(100) {
                    0..15 if i < steps && unsent.len() < 4 * MAX_REQUEST => {
                        seq = seq.wrapping_add(1) % SEQ_NONE;
                        if bus_seq.is_none() && rng.below(3) == 0 {
                            let len = 1 + rng.below(250) as usize;
                            let data: Vec<u8> = (0..len).map(|i| (i as u16 ^ seq) as u8).collect();
                            let request = if cfg!(feature = "instrument") && rng.below(3) == 0 {
                                wire_request(seq, &data, &mut frames)
                            } else {
                                let (request, frame) = noreply_write(seq, &data);
                                frames.push(frame);
                                request
                            };
                            unsent.extend_from_slice(&request);
                            bus_seq = Some(seq);
                            bus_seqs.push(seq);
                        } else {
                            let len = if long {
                                300 + rng.below((MAX_REQUEST - 299) as u32) as usize
                            } else if rng.below(8) == 0 {
                                5 + rng.below((MAX_REQUEST - 4) as u32) as usize
                            } else {
                                5 + rng.below(60) as usize
                            };
                            unsent.extend_from_slice(&request(seq, len));
                        }
                        sent.push(seq);
                    }
                    15..40
                        if ep.out_accepting()
                            && !unsent.is_empty()
                            && (!long || i >= steps || unsent.len() >= mps) =>
                    {
                        let n = if !long && rng.below(4) == 0 {
                            1 + rng.below(mps as u32) as usize
                        } else {
                            mps
                        };
                        let n = n.min(unsent.len());
                        let packet: Vec<u8> = unsent.drain(..n).collect();
                        ep.host_out(&packet, true);
                        p.poll();
                    }
                    40..60 => {
                        serve(&mut p, &mut r);
                    }
                    60..70 => r.server.pump(&mut r.bus, &mut p.sink()),
                    70..80 if p.can_send() => {
                        p.send_packet();
                    }
                    80..90 if ep.in_armed() => host_takes(&mut p, &ep),
                    // Phases of a slow bus, where a frame stays on the wire
                    // while packets keep coming.
                    90.. if in_flight && (i / 700 % 3 != 2 || rng.below(20) == 0) => {
                        r.wire.complete();
                        in_flight = false;
                        r.bus.on_tx_complete();
                    }
                    _ => {}
                }
                if p.out.busy() && !p.out.pending() {
                    waiting += 1;
                }
                for op in r.wire.log() {
                    if let WireOp::Send(bytes) = op {
                        assert!(!in_flight, "one frame at a time");
                        wire.push(bytes);
                        in_flight = true;
                    }
                }
                r.wire.clear();
                for op in ep.log() {
                    match op {
                        EpOp::OutAccept { offset } if offset > 0 => continued += 1,
                        EpOp::OutPark { offset: 0, .. } => at_base += 1,
                        _ => {}
                    }
                }
                ep.clear();
                let host = ep.host_in();
                for packet in &host[read..] {
                    stream.extend_from_slice(packet);
                }
                read = host.len();
                while stream.len() >= 2 {
                    let len = 2 + u16::from_le_bytes([stream[0], stream[1]]) as usize;
                    if stream.len() < len {
                        break;
                    }
                    let record: Vec<u8> = stream.drain(..len).collect();
                    let (Resp::Done { seq, .. } | Resp::Error { seq, .. }) = Resp::parse(&record)
                    else {
                        panic!("a FRAME on a NOREPLY write");
                    };
                    if Some(seq) == bus_seq {
                        bus_seq = None;
                    }
                    got.push(seq);
                }
            }
            assert_eq!(wire, frames, "mps {mps} seed {seed}");
            // Every request answered once: the immediate ones in the order
            // sent, the bus ones in theirs.
            let pos = |s: &u16| sent.iter().position(|x| x == s).unwrap();
            let mut all = got.clone();
            all.sort_by_key(pos);
            assert_eq!(all, sent, "each once");
            let (bus, immediate): (Vec<u16>, Vec<u16>) =
                got.iter().partition(|s| bus_seqs.contains(s));
            assert_eq!(bus, bus_seqs);
            assert!(immediate.windows(2).all(|w| pos(&w[0]) < pos(&w[1])));
            if !cfg!(miri) {
                assert!(wire.len() > 30, "frames: {}", wire.len());
                assert!(continued > 500, "continued in place: {continued}");
                assert!(at_base > 30, "back at the base: {at_base}");
                // At 64 bytes a packet nearly always finds room clear of
                // the frame.
                assert!(mps < 512 || waiting > 30, "waits on the frame: {waiting}");
            }
        }
    }
}

/// The three ways a session opens, from an enumerated pipe.
fn open_a_session(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, how: usize) {
    if how == 0 {
        step(p, ep, UsbEvent::BusReset);
    }
    if how < 2 {
        control_write(p, ep, setup(0x00, 9, 1, 0, 0));
    } else {
        control_write(p, ep, setup(0x41, OPEN_SESSION, 0, 0, 0));
    }
}

#[test]
fn a_new_session_never_sends_an_old_byte() {
    for (hs, _) in SPEEDS {
        for how in 0..3 {
            let (mut p, ep) = enumerated(hs);
            queue(&mut p, &[0xAA; 1000]);
            arm(&mut p, &[0xAB; 10]);
            assert!(ep.in_armed());
            open_a_session(&mut p, &ep, how);
            assert!(!ep.in_armed(), "the packet in flight parked");
            assert!(p.take_new_session());
            assert!(!p.can_send(), "the old records are gone");
            queue(&mut p, &[0x55; 700]);
            drain(&mut p, &ep);
            let got: Vec<u8> = ep.host_in().concat();
            assert_eq!(got, [0x55; 700], "session opener {how}");
        }
    }
}

#[test]
fn a_new_session_inside_the_loader_flush_sends_no_old_byte() {
    for (hs, _) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        queue(&mut p, &[0xAA; 3000]);
        ep.set_host_reads(true);
        let calls = Cell::new(0u32);
        let host = ep.clone();
        p.flush(
            || {
                calls.set(calls.get() + 1);
                if calls.get() == 4 {
                    // The host resets the bus and configures the device
                    // again before the queue is out.
                    host.event(UsbEvent::BusReset);
                    host.event(setup(0x00, 9, 1, 0, 0));
                    host.event(EP0_IN);
                }
                calls.get()
            },
            1,
        );
        let log = ep.log();
        let reset = log
            .iter()
            .position(|op| *op == EpOp::Finish(UsbEvent::BusReset))
            .expect("the reset was serviced");
        assert!(reset > 0, "a packet left before the reset");
        assert!(
            !log[reset..]
                .iter()
                .any(|op| matches!(op, EpOp::InSend { .. })),
            "no packet after the reset"
        );
        assert!(p.take_new_session());
        assert!(!p.can_send());
    }
}

/// Thirteen whole slots, then two 256-byte records that wrap to the base as
/// soon as the host has read past their room. Returns the bytes queued, in
/// order, with everything drained.
fn wrap_scene(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) -> Vec<u8> {
    let mut queued = Vec::new();
    for i in 0..13u8 {
        let record: Vec<u8> = (0..MAX_RESPONSE).map(|j| i ^ j as u8).collect();
        queue(p, &record);
        queued.extend_from_slice(&record);
    }
    ep.clear();
    for i in 0..2u8 {
        let record = [0xC0 | i; 256];
        while !try_queue(p, &record) {
            p.send_packet();
            host_takes(p, ep);
        }
        queued.extend_from_slice(&record);
    }
    while p.can_send() {
        p.send_packet();
        host_takes(p, ep);
    }
    queued
}

#[test]
fn a_record_that_does_not_fit_starts_at_the_base() {
    for (hs, _) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let queued = wrap_scene(&mut p, &ep);
        let spans = ep.in_spans();
        let base = spans[1..].iter().position(|&(at, _)| at == 0).unwrap() + 1;
        let first = &ep.in_packets()[base].0;
        assert!(!first.is_empty() && first.iter().take(256).all(|&b| b == 0xC0));
        assert_eq!(ep.host_in().concat(), queued, "whole and in order");
    }
}

#[test]
fn a_packet_ends_at_the_mark() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        wrap_scene(&mut p, &ep);
        let spans = ep.in_spans();
        let base = spans[1..].iter().position(|&(at, _)| at == 0).unwrap() + 1;
        let (at, n) = spans[base - 1];
        assert_eq!(at + n, 13 * MAX_RESPONSE, "mps {mps}");
        assert!(n < mps, "short where the queue wraps");
    }
}

#[test]
fn a_short_packet_at_the_mark_owes_no_zlp() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        wrap_scene(&mut p, &ep);
        let lens: Vec<usize> = ep.in_spans().iter().map(|&(_, n)| n).collect();
        let base = ep.in_spans()[1..]
            .iter()
            .position(|&(at, _)| at == 0)
            .unwrap()
            + 1;
        assert!(lens[base] > 0, "the burst goes on after the short packet");
        assert_eq!(
            lens[lens.len() - 2..],
            [mps, 0],
            "512 bytes past the base end on a full packet and owe the zlp"
        );
        assert_eq!(lens.iter().filter(|&&n| n == 0).count(), 1);
    }
}

#[test]
fn every_packet_starts_on_a_word() {
    for (hs, _) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut queued = Vec::new();
        // Each record leaves while the next one is queued behind it, so
        // the queue never idles back to its base.
        for len in 1..=40u8 {
            let record = vec![len; len as usize];
            queue(&mut p, &record);
            queued.extend_from_slice(&record);
            if ep.in_armed() {
                host_takes(&mut p, &ep);
            }
            p.send_packet();
        }
        host_takes(&mut p, &ep);
        let spans = ep.in_spans();
        assert!(spans.iter().all(|&(at, _)| at % 4 == 0), "{spans:?}");
        assert!(spans.windows(2).all(|w| w[1].0 - (w[0].0 + w[0].1) < 4));
        assert!(spans.last().unwrap().0 > 0, "never back at the base");
        assert_eq!(ep.host_in().concat(), queued);
    }
}

#[test]
fn a_slot_never_overlaps_the_packet_in_flight() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut queued = Vec::new();
        for i in 0..13u8 {
            let record = vec![i; MAX_RESPONSE];
            queue(&mut p, &record);
            queued.extend_from_slice(&record);
        }
        p.send_packet();
        assert!(
            !try_queue(&mut p, &[0xEE; 1]),
            "the next slot wraps onto the packet in flight"
        );
        let mut extra = 0;
        while ep.in_armed() {
            // Every slot handed out is written whole: a slot over the
            // packet in flight changes its bytes before the host reads
            // them, which the fake refuses.
            while extra < 20 {
                let fill = 0xE0 | (extra as u8 % 16);
                if !p.sink().record(|slot| {
                    slot.fill(fill);
                    MAX_RESPONSE
                }) {
                    break;
                }
                queued.extend_from_slice(&[fill; MAX_RESPONSE]);
                extra += 1;
            }
            host_takes(&mut p, &ep);
            if p.can_send() {
                p.send_packet();
            }
        }
        assert_eq!(extra, 20, "mps {mps}");
        assert_eq!(ep.host_in().concat(), queued, "mps {mps}");
    }
}

#[test]
fn a_packet_of_requests_is_answered_in_full_through_the_queue() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        let packet: Vec<u8> = (0..102)
            .flat_map(|seq| req(kind::GET_INFO, seq, &[]))
            .collect();
        for chunk in packet.chunks(mps) {
            ep.host_out(chunk, true);
            p.poll();
            while take_pending(&mut p, &mut r) {
                if p.can_send() {
                    p.send_packet();
                    host_takes(&mut p, &ep);
                }
            }
        }
        while p.can_send() {
            p.send_packet();
            host_takes(&mut p, &ep);
        }
        let stream = ep.host_in().concat();
        let mut seqs = Vec::new();
        let mut at = 0;
        while at < stream.len() {
            let len = 2 + u16::from_le_bytes([stream[at], stream[at + 1]]) as usize;
            match Resp::parse(&stream[at..at + len]) {
                Resp::Done {
                    seq,
                    kind: kind::GET_INFO,
                    ..
                } => seqs.push(seq),
                other => panic!("{other:?}"),
            }
            at += len;
        }
        assert_eq!(seqs, (0..102).collect::<Vec<u16>>(), "mps {mps}");
    }
}

/// Offers the waiting OUT packet to the server once. Returns true while
/// part of it still waits.
fn take_pending(p: &mut Pipe<FakeEndpoints>, r: &mut Rig) -> bool {
    serve(p, r);
    p.out.pending()
}

/// A small deterministic generator for the walk.
struct XorShift(u32);

impl XorShift {
    fn below(&mut self, n: u32) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0 % n
    }
}

/// Records of every length a slot takes, packets armed and read in any
/// order, and now and then a new session: the host reads each session's
/// records whole and in order, no packet starts off a word, no slot
/// overlaps a packet in flight (both refused by the fake), and every burst
/// the host reads to its end closes on a short packet.
#[test]
fn the_host_reads_every_record_in_order_whatever_the_lengths() {
    // Under Miri a short walk checks the memory model, and the native run
    // carries the coverage.
    let (steps, session_odds, seeds) = if cfg!(miri) {
        (1_500, 300, &[1u32][..])
    } else {
        (20_000, 500, &[1, 0x9E37_79B9, 0xDEAD_BEEF][..])
    };
    for (hs, mps) in SPEEDS {
        for &seed in seeds {
            let (mut p, ep) = enumerated(hs);
            let mut rng = XorShift(seed);
            let mut fill = 0u8;
            // Each session's records, and where its packets start in the
            // host's log.
            let mut sessions: Vec<(Vec<u8>, usize)> = vec![(Vec::new(), 0)];
            let mut short_at_mark = 0;
            for i in 0..steps {
                // Phases that fill the queue and phases that drain it.
                let (queue_below, send_below) = if i / 300 % 2 == 0 {
                    (600, 800)
                } else {
                    (150, 550)
                };
                if rng.below(session_odds) == 0 {
                    open_a_session(&mut p, &ep, rng.below(3) as usize);
                    assert!(p.take_new_session());
                    sessions.push((Vec::new(), ep.host_in().len()));
                    continue;
                }
                match rng.below(1000) {
                    r if r < queue_below => {
                        let len = 5 + rng.below(MAX_RESPONSE as u32 - 4) as usize;
                        let mut record = Vec::new();
                        p.sink().record(|slot| {
                            slot.fill(0xEE);
                            for b in &mut slot[..len] {
                                fill = fill.wrapping_add(1);
                                *b = fill;
                            }
                            record.extend_from_slice(&slot[..len]);
                            len
                        });
                        sessions.last_mut().unwrap().0.extend_from_slice(&record);
                    }
                    r if r < send_below => {
                        if p.can_send() {
                            p.send_packet();
                            let &(_, n) = ep.in_spans().last().unwrap();
                            if n < mps && !p.queue.is_empty() {
                                short_at_mark += 1;
                            }
                        }
                    }
                    _ => {
                        if ep.in_armed() {
                            host_takes(&mut p, &ep);
                        }
                    }
                }
            }
            while p.can_send() || ep.in_armed() {
                if ep.in_armed() {
                    host_takes(&mut p, &ep);
                }
                if p.can_send() {
                    p.send_packet();
                }
            }
            let host = ep.host_in();
            assert!(host.last().is_none_or(|last| last.len() < mps));
            let ends: Vec<usize> = sessions[1..]
                .iter()
                .map(|s| s.1)
                .chain([host.len()])
                .collect();
            for (i, ((records, start), end)) in sessions.iter().zip(ends).enumerate() {
                let got = host[*start..end].concat();
                if i + 1 == sessions.len() {
                    assert_eq!(&got, records, "the last session whole");
                } else {
                    assert!(
                        records.starts_with(&got),
                        "session {i}: a prefix of its own records"
                    );
                }
            }
            if !cfg!(miri) {
                assert!(sessions.len() > 30, "sessions: {}", sessions.len());
                assert!(short_at_mark > 20, "wraps: {short_at_mark}");
            }
        }
    }
}

// --- the flush ahead of the loader reset ----------------------------------------

#[test]
fn the_iap_done_and_its_zlp_leave_before_the_reset() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig_on(ep.store());
        let mut done = [0u8; 16];
        let done_len = response::done(&mut done, 0x31, ADAPTER_IAP, &()).unwrap();
        queue(&mut p, &vec![0xF0; mps - done_len]);
        ep.host_out(&req(ADAPTER_IAP, 0x31, &[]), true);
        p.poll();
        assert!(serve(&mut p, &mut r));
        assert_eq!(take_out(&mut p, &ep), None, "the request taken whole");
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::EnterLoader)
        );

        ep.clear();
        ep.set_host_reads(true);
        let t = Cell::new(0u32);
        p.flush(
            || {
                t.set(t.get() + 1);
                t.get()
            },
            1,
        );
        assert!(t.get() < FLUSH_BOUND_US, "returned once the queue was out");
        let packets = ep.in_packets();
        assert_eq!(packets.len(), 2, "mps {mps}");
        assert_eq!(packets[0].0.len(), mps);
        assert_eq!(
            Resp::parse(&packets[0].0[mps - done_len..]),
            Resp::Done {
                seq: 0x31,
                kind: ADAPTER_IAP,
                result: vec![]
            }
        );
        assert_eq!(packets[1].0, [], "the zlp ends the burst");
    }
}

#[test]
fn a_host_that_stops_reading_holds_the_flush_only_to_its_bound() {
    let (mut p, ep) = enumerated(true);
    queue(&mut p, &vec![0xA5; 1500]);
    let t = Cell::new(0u32);
    let ticks_per_us = 3;
    p.flush(
        || {
            t.set(t.get().wrapping_add(1000));
            t.get()
        },
        ticks_per_us,
    );
    let bound = FLUSH_BOUND_US * ticks_per_us;
    assert!(t.get() >= bound && t.get() <= bound + 2000, "{}", t.get());
    assert_eq!(ep.in_packets().len(), 1, "one packet armed, never read");
}

// --- a host that writes without reading ----------------------------------------

/// Requests of a full-speed packet and one byte, so request starts straddle
/// packets, continue in place and move to the base.
const STALL_REQUEST_LEN: usize = 65;

/// A NOREPLY WRITE of zeros to id 0, which is no target, as a request of
/// [`STALL_REQUEST_LEN`] bytes. The engine refuses it before the wire, so
/// the server answers it at once with an ERROR BAD_ID and no frame is ever
/// held in the request buffer.
fn stall_request(seq: u16) -> Vec<u8> {
    let inst = Inst::instruction(Opcode::Write, Inst::FLAG_NOREPLY);
    let data = [0; STALL_REQUEST_LEN - HEADER - 2 - 2];
    let mut payload = [0u8; STALL_REQUEST_LEN];
    let n = build::write(&mut payload, 0, &data).unwrap();
    let mut body = vec![0, inst.as_byte()];
    body.extend_from_slice(&payload[..n]);
    let request = req(kind::OSC_EXCHANGE, seq, &body);
    assert_eq!(request.len(), STALL_REQUEST_LEN);
    request
}

/// Requests in one transfer that leave the OUT endpoint parked with twice
/// the request buffer unsent. The server takes a request only while the
/// queue has a slot, and the smallest answer is an ERROR of 7 bytes, so the
/// queue is full after at most `(IN_QUEUE_LEN - MAX_RESPONSE) / 7 + 1`
/// answers. One more request is counted for a stream of bus requests,
/// whose last request taken may still be on the bus. Behind the requests
/// taken, the endpoint holds the start of one request and one packet.
fn stall_requests() -> usize {
    let answers = (IN_QUEUE_LEN - MAX_RESPONSE) / (HEADER + 2) + 1;
    let accepted = (answers + 1) * STALL_REQUEST_LEN + STALL_REQUEST_LEN - 1 + BULK_MPS_HS;
    (accepted + 2 * REQUEST_BUFFER_LEN).div_ceil(STALL_REQUEST_LEN)
}

/// What a host that wrote without reading saw.
#[derive(Debug)]
struct Stalled {
    /// Bytes of the first transfer the endpoint had not taken when it
    /// stopped taking packets.
    unsent: usize,
    /// Moves of a request start to the base made while the host had a
    /// packet waiting.
    to_base: usize,
    /// Accepts whose parked room lay over the request start moved to the
    /// base.
    over_partial: usize,
}

/// Runs the main loop over a host that writes `transfers` of
/// [`stall_requests`] requests in full packets without reading until the
/// endpoint stops taking packets, and then reads every answer.
fn stall_then_read(hs: bool, mps: usize, transfers: usize) -> Stalled {
    let (mut p, ep) = enumerated(hs);
    let mut r = rig_on(ep.store());
    let mut packets: VecDeque<(usize, Vec<u8>)> = VecDeque::new();
    let mut seqs = Vec::new();
    for t in 0..transfers {
        let mut stream = Vec::new();
        for _ in 0..stall_requests() {
            let seq = seqs.len() as u16;
            stream.extend(stall_request(seq));
            seqs.push(seq);
        }
        for packet in stream.chunks(mps) {
            packets.push_back((t, packet.to_vec()));
        }
    }
    let mut unsent = None;
    let mut to_base = 0;
    let mut last_sent = 0;
    let mut pass = 0;
    loop {
        pass += 1;
        assert!(pass < 1_000_000, "the loop never settles");
        if ep.out_accepting()
            && let Some((_, packet)) = packets.pop_front()
        {
            ep.host_out(&packet, true);
            last_sent = pass;
        }
        p.poll();
        let before = p.out.unparsed();
        ep.clear();
        serve(&mut p, &mut r);
        for op in ep.log() {
            if let EpOp::OutAccept { offset } = op
                && !p.out.unparsed().is_empty()
                && offset < before.end
                && !packets.is_empty()
            {
                to_base += 1;
            }
        }
        r.server.pump(&mut r.bus, &mut p.sink());
        if p.can_send() {
            p.send_packet();
        }
        if unsent.is_none() && pass - last_sent > 100 {
            assert!(!ep.out_accepting(), "the endpoint parked");
            assert!(!p.queue.can_reserve(MAX_RESPONSE), "parked on a full queue");
            unsent = Some(
                packets
                    .iter()
                    .filter(|(t, _)| *t == 0)
                    .map(|(_, b)| b.len())
                    .sum(),
            );
            if ep.in_armed() {
                ep.event(EP1_IN);
            }
            ep.set_host_reads(true);
        }
        if unsent.is_some()
            && packets.is_empty()
            && ep.out_accepting()
            && !p.out.busy()
            && !p.can_send()
            && !ep.in_armed()
        {
            break;
        }
    }
    assert!(r.wire.log().is_empty(), "no frame on the bus");
    let answers: Vec<Resp> = records(&ep.host_in().concat())
        .iter()
        .map(|r| Resp::parse(r))
        .collect();
    let want: Vec<Resp> = seqs
        .iter()
        .map(|&seq| Resp::Error {
            seq,
            kind: kind::OSC_EXCHANGE,
            code: ErrorCode::BadId,
        })
        .collect();
    assert_eq!(
        answers, want,
        "mps {mps}: each request answered once, in order"
    );
    Stalled {
        unsent: unsent.unwrap(),
        to_base,
        over_partial: ep.park_over_partial(),
    }
}

/// A host that writes requests without reading, as the hardware tests of
/// refused OUT packets do, parks the OUT endpoint on a full queue with
/// twice the request buffer of its transfer unsent. Before that, request
/// starts moved to the base under the parked room while the host kept
/// sending. Once it reads, every request is answered once, in order. At
/// high speed a second transfer is queued behind the first.
#[test]
fn a_host_that_writes_without_reading_parks_the_endpoint_until_it_reads() {
    // Under Miri the full-speed case checks the memory model, and the native
    // run carries both.
    let speeds = if cfg!(miri) {
        &SPEEDS[1..]
    } else {
        &SPEEDS[..]
    };
    for &(hs, mps) in speeds {
        let transfers = if hs { 2 } else { 1 };
        let s = stall_then_read(hs, mps, transfers);
        assert!(s.unsent >= 2 * REQUEST_BUFFER_LEN, "mps {mps}: {s:?}");
        assert!(s.to_base > 0 && s.over_partial > 0, "mps {mps}: {s:?}");
    }
}

/// Every descriptor the device sends, at both speeds, for the identity of
/// the WCH-LinkE image and a fixed UID, as `testdata/descriptors.txt` holds
/// them.
#[test]
fn the_descriptors_keep_their_bytes() {
    let mut dump = std::string::String::new();
    for (hs, speed) in [(true, "high"), (false, "full")] {
        let ep = FakeEndpoints::new(hs);
        let identity = Identity {
            product: "osc-adapter-wchlinke",
            serial: &UID,
            max_power_ma: 500,
        };
        let mut p = Pipe::new(ep.clone(), &identity);
        step(&mut p, &ep, UsbEvent::BusReset);
        let mut reads = vec![
            ("device", get_descriptor(1, 0, 0xFFFF)),
            ("configuration", get_descriptor(2, 0, 0xFFFF)),
        ];
        for (name, i) in [
            ("string 0", 0),
            ("string 1", 1),
            ("string 2", 2),
            ("string 3", 3),
            ("string 4", 4),
        ] {
            reads.push((name, get_descriptor(3, i, 0xFFFF)));
        }
        reads.push(("qualifier", get_descriptor(6, 0, 0xFFFF)));
        reads.push(("other-speed", get_descriptor(7, 0, 0xFFFF)));
        reads.push(("bos", get_descriptor(15, 0, 0xFFFF)));
        reads.push(("ms-os-2.0", setup(0xC0, 0x20, 0, 7, 0xFFFF)));
        for (name, read) in reads {
            let bytes = control_read(&mut p, &ep, read);
            let hex: std::string::String = bytes.iter().map(|b| std::format!("{b:02x}")).collect();
            dump.push_str(&std::format!("{speed} {name}: {hex}\n"));
        }
    }
    assert_eq!(dump, include_str!("testdata/descriptors.txt"));
}
