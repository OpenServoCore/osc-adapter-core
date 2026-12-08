//! Protocol-server rig: the production server over the engine on the fakes.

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
