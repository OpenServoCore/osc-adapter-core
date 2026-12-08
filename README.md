# osc-adapter-core

[![CI](https://github.com/OpenServoCore/osc-adapter-core/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-adapter-core/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)
[![Rust 1.92+](https://img.shields.io/badge/rust-1.92%2B-orange)](https://github.com/OpenServoCore/osc-adapter-core/blob/main/Cargo.toml)

osc-adapter-core is the chip-independent part of the OSC USB adapter firmware. It holds the protocol server, the USB device and the activity LED.

The OSC USB adapter connects a PC to a bus of [OpenServoCore](https://github.com/OpenServoCore) smart servos. A client on the PC sends it requests over USB, and the adapter runs them on the servo bus and sends back the replies. This crate holds everything in that firmware that does not depend on the chip, so a port to a new chip writes only the drivers for that chip. To use an adapter and not port one, flash [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32), the port to the CH32V305, onto a WCH-LinkE debug probe.

## Highlights

- The whole adapter side of the OSC adapter protocol, including firmware updates of the servos and of the adapter itself.
- A USB 2.0 vendor device with one bulk pair, at high speed or full speed. Windows binds its WinUSB driver with no install.
- `no_std`, allocation-free and with no statics. The chip supplies the drivers for its USB controller, its pins and its UART and timer.

## Getting started

The crate needs Rust 1.92 or later. It is not on crates.io. A project takes it from git, together with the two crates its API uses:

```toml
[dependencies]
osc-adapter-core = { git = "https://github.com/OpenServoCore/osc-adapter-core", branch = "main" }
osc-adapter-protocol = { git = "https://github.com/OpenServoCore/osc-adapter-protocol", branch = "main" }
osc-bus-controller = { git = "https://github.com/OpenServoCore/osc-bus-controller", branch = "main" }
```

A port implements `Endpoints` of `osc_adapter_core::traits` for its USB device controller. It implements `DigitalOut` of the same module for the LED and the rail pins. It also implements the provider traits of the bus engine, which [osc-bus-controller](https://github.com/OpenServoCore/osc-bus-controller) describes. The main loop of the port then moves bytes between the USB pipe, the protocol server and the engine, in the order below. In the sketch, `Board` stands for what the port supplies besides the drivers. The sketch leaves out the LED (`osc_adapter_core::led::Led`):

```rust
use osc_adapter_core::pipe::{Identity, Pipe};
use osc_adapter_core::server::{AdapterRequest, ProtocolServer, Rails};
use osc_adapter_core::traits::Endpoints;
use osc_adapter_protocol::code::Features;
use osc_bus_controller::engine::BusController;
use osc_bus_controller::traits::{Deadline, Providers};

trait Board {
    /// Runs `f` with the bus engine's interrupts masked.
    fn masked<R>(f: impl FnOnce() -> R) -> R;
    /// Ticks since boot, at the rate of the engine's `Deadline`.
    fn ticks(&self) -> u64;
    fn set_rail_3v3(&mut self, on: bool);
    /// Resets the chip into its update loader.
    fn enter_loader(&mut self) -> !;
}

fn serve<E: Endpoints, P: Providers, B: Board>(
    endpoints: E,
    bus: &mut BusController<P>,
    board: &mut B,
    serial: &[u8],
) -> ! {
    let identity = Identity { product: "my-adapter", serial, max_power_ma: 100 };
    let mut pipe = Pipe::new(endpoints, &identity);
    // Rail bit 0 is 3V3 and bit 1 is 5V. This board has a 3V3 rail, off at boot.
    let rails = Rails { present: 0b01, boot: 0 };
    let features = Features::RAILS | Features::ADAPTER_IAP | Features::TINYBOOT;
    let mut server = ProtocolServer::new(features, rails);
    loop {
        pipe.poll();
        if pipe.take_new_session() {
            B::masked(|| server.reset_session(bus));
        }
        pipe.receive(|bytes, sink| {
            server.set_uptime_ticks(board.ticks());
            B::masked(|| server.on_pipe(bytes, bus, sink))
        });
        match server.take_adapter_request() {
            Some(AdapterRequest::SetRails { v3v3, .. }) => board.set_rail_3v3(v3v3),
            Some(AdapterRequest::EnterLoader) => {
                // Send the answer to the loader request before the reset.
                pipe.flush(|| board.ticks() as u32, P::Deadline::TICKS_PER_US);
                board.enter_loader();
            }
            _ => {}
        }
        B::masked(|| server.pump(bus, &mut pipe.sink()));
        pipe.send_packet();
    }
}
```

The main loop of [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32/blob/main/src/runtime/run.rs) is a complete one, with the LED.

## Feature flags

| Feature | Default | What it adds |
|---|---|---|
| `instrument` | off | The instrument requests of the protocol: raw wire operations, wire-edge capture and a request that makes the adapter panic. A second entry point, `ProtocolServer::on_pipe_instrumented`, serves them. A port calls it in place of `on_pipe`. It asks for an engine whose providers also implement `InstrumentProviders` of osc-bus-controller, which adds the edge capture. If the port does not call the second entry point, the feature changes nothing. `on_pipe` answers the instrument requests UNSUPPORTED, and a port written without the feature also builds with it. The feature also turns on `instrument` in osc-adapter-protocol and in osc-bus-controller. |

## Concepts

**One buffer for requests and frames.** The request buffer the USB OUT endpoint writes into is the same memory as the bus engine's `FrameStore`. The protocol server parses each request where the endpoint wrote it, and the engine sends the bus frame from those bytes. A port binds both providers to that one buffer. `ProtocolServer::on_pipe` returns the bytes the engine still sends from. The port passes them to the pipe, and the pipe writes no packet over them.

**What the USB controller must do.** The pipe keeps the data toggles and the sessions in software. It expects a controller that moves packets by DMA. While the pipe handles an event, the controller answers the host with NAK on the endpoint of that event. The `Endpoints` docs list every requirement. One requirement, in the `out_park` docs, is about the packets that the controller refuses. A port to a new controller has to check that requirement on the hardware.

**Sessions.** A bus reset, `SET_CONFIGURATION` or the protocol's open-session request starts a new session. `Pipe::take_new_session` reports it once, and the main loop calls `ProtocolServer::reset_session`, which cancels the bus request still running.

**Adapter requests.** The protocol server answers two requests itself. They are the request for the power rails (RAILS) and the request for the adapter's own update loader (ADAPTER_IAP). The protocol server hands each action to the chip through `take_adapter_request`, one action per call. The main loop asks for an action on every pass. The chip drives the rail pins, or flushes the pipe and enters its loader. The features passed to `ProtocolServer::new` are what INFO reports, so a board leaves out what it does not have.

**Interrupts.** The bus engine also runs in the chip's interrupts. Thus the port makes sure that the main loop and those interrupts never use it at the same time. osc-adapter-ch32 masks them during every main-loop call that takes the engine.

## Further reading

- The API docs, built with `cargo doc --open` from a project that depends on the crate. The `ProtocolServer` docs give the order of the main loop, and the `Endpoints` docs hold the full USB controller contract.
- [The OSC adapter protocol specification](https://github.com/OpenServoCore/osc-adapter-protocol/blob/main/docs/specification.md): every request the protocol server answers, and the USB carrier the pipe implements.
- [osc-bus-controller](https://github.com/OpenServoCore/osc-bus-controller): the bus engine and its provider traits.
- [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32): the port to the CH32V305 on a WCH-LinkE.

## Contributing

There is no separate contributing guide. CI runs these checks on every pull request, and they can be run locally first:

```sh
cargo fmt --all -- --check
cargo clippy --all-targets -- -D warnings
cargo clippy --all-targets --features instrument -- -D warnings
cargo test
cargo test --features instrument
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --features instrument
```

CI also runs the tests with `instrument` on Rust 1.92 and under Miri (`cargo +nightly miri test --features instrument`).

## License

Licensed under either of [Apache License, Version 2.0](https://github.com/OpenServoCore/osc-adapter-core/blob/main/LICENSE-APACHE) or [MIT license](https://github.com/OpenServoCore/osc-adapter-core/blob/main/LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
