# osc-adapter-core

[![CI](https://github.com/OpenServoCore/osc-adapter-core/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-adapter-core/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)
[![Rust 1.92+](https://img.shields.io/badge/rust-1.92%2B-orange)](Cargo.toml)

osc-adapter-core is the chip-independent part of the OSC USB adapter firmware. It holds the protocol server, the USB device and the activity LED.

The OSC USB adapter connects a PC to a bus of [OpenServoCore](https://github.com/OpenServoCore) smart servos. It runs on a WCH-LinkE debug probe with the [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32) firmware. A client on the PC sends it requests over USB, and the adapter runs them on the servo bus and sends back the replies. This crate holds everything in that firmware that does not depend on the chip. Its protocol server turns the records of the OSC adapter protocol ([osc-adapter-protocol](https://github.com/OpenServoCore/osc-adapter-protocol)) into commands for the bus engine of [osc-bus-controller](https://github.com/OpenServoCore/osc-bus-controller) and turns the engine's events back into records. Its USB pipe carries those records. A port to a new chip writes only the drivers for that chip.

## Highlights

- The adapter's whole side of the OSC adapter protocol: sessions, servos running their firmware and servos waiting in their bootloader, the adapter's info record, its power rails and the hand-off to its own update loader.
- A USB 2.0 vendor device with one bulk pair, at high speed or full speed. Windows binds its WinUSB driver with no install.
- `no_std`, allocation-free and with no statics. The chip supplies the drivers for its USB controller, its pins and its UART and timer.
- To use an adapter without building one, flash [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32) onto a WCH-LinkE.

## Getting started

The crate needs Rust 1.92 or later. It is not on crates.io, so it is taken from git, together with the two crates its API uses:

```toml
[dependencies]
osc-adapter-core = { git = "https://github.com/OpenServoCore/osc-adapter-core", branch = "main" }
osc-adapter-protocol = { git = "https://github.com/OpenServoCore/osc-adapter-protocol", branch = "main" }
osc-bus-controller = { git = "https://github.com/OpenServoCore/osc-bus-controller", branch = "main" }
```

A port implements `Endpoints` of `osc_adapter_core::traits` for its USB device controller. It implements `DigitalOut` of the same module for the LED and the rail pins. It also implements the five provider traits of the bus engine (the receive ring, a deadline timer, the transmitter, the UART rate and the frame store), which [osc-bus-controller](https://github.com/OpenServoCore/osc-bus-controller) describes. The main loop of the port then moves bytes between the USB pipe, the protocol server and the engine. The main loop below leaves out the LED (`osc_adapter_core::led::Led`) and the loader hand-off:

```rust
use osc_adapter_core::server::{AdapterRequest, ProtocolServer, Rails};
use osc_adapter_core::pipe::{Identity, Pipe};
use osc_adapter_core::traits::Endpoints;
use osc_adapter_protocol::code::Features;
use osc_bus_controller::engine::BusController;
use osc_bus_controller::traits::Providers;

fn serve<E: Endpoints, P: Providers>(endpoints: E, bus: &mut BusController<P>, serial: &[u8]) -> ! {
    let identity = Identity { product: "my-adapter", serial, max_power_ma: 100 };
    let mut pipe = Pipe::new(endpoints, &identity);
    // The adapter serves the rails request and servos in their tinyboot bootloader.
    // Rail bit 0 is 3V3 and bit 1 is 5V. This board has a 3V3 rail, off at boot.
    let mut server = ProtocolServer::new(Features::RAILS | Features::TINYBOOT, Rails { present: 0b01, boot: 0 });
    // A port masks the engine's interrupts around every call that takes `bus`.
    // This sketch leaves that out (see Concepts).
    loop {
        pipe.poll();
        if pipe.take_new_session() {
            server.reset_session(bus);
        }
        pipe.receive(|bytes, sink| {
            let taken = server.on_pipe(bytes, bus, sink);
            // The bytes the bus still sends a frame from, which the pipe must not write over.
            (taken, bus.held().map(|h| h.at..h.end()))
        });
        if let Some(AdapterRequest::SetRails { v3v3, v5 }) = server.take_adapter_request() {
            // Drive the rail pins to the two levels.
            let _ = (v3v3, v5);
        }
        server.pump(bus, &mut pipe.sink());
        if pipe.can_send() {
            pipe.send_packet();
        }
    }
}
```

The main loop of [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32/blob/main/src/runtime/run.rs) is a complete one, with the LED, the loader hand-off and the interrupt masking around the engine.

## Feature flags

| Feature | Default | What it adds |
|---|---|---|
| `instrument` | off | The instrument requests of the protocol: raw wire operations, wire-edge capture and a request that makes the adapter panic. `ProtocolServer::on_pipe_instrumented` serves them, for an engine whose providers also implement `InstrumentProviders` of osc-bus-controller, which adds the edge capture. The feature only adds items: `on_pipe` and the rest of the API stay as they are, so a port written without it also builds with it. Turns on `instrument` in osc-adapter-protocol and in osc-bus-controller. |

## Concepts

**One buffer for requests and frames.** The request buffer the USB OUT endpoint writes into is the same memory as the bus engine's `FrameStore`. The protocol server parses each request where the endpoint wrote it, and the engine sends the bus frame from those bytes. A port binds both providers to that one buffer. `BusController::held` tells the pipe which bytes the engine still sends from, and the pipe writes no packet over them.

**What the USB controller must do.** The pipe keeps the data toggles and the sessions in software and expects a controller that moves packets by DMA. While the pipe handles an event, the controller answers the host with NAK on that endpoint. The `Endpoints` docs list every requirement. One of them is about packets the controller refuses, and a port to a new controller has to check it on its hardware.

**Sessions.** A bus reset, `SET_CONFIGURATION` or the protocol's open-session request starts a new session. `Pipe::take_new_session` reports it once, and the main loop calls `ProtocolServer::reset_session`, which cancels the bus request still running.

**Adapter requests.** The protocol server answers two requests itself. They are the request for the power rails (RAILS) and the request for the adapter's own update loader (ADAPTER_IAP). The protocol server hands the action to the chip through `take_adapter_request`. The chip drives the rail pins, or flushes the pipe and enters its loader. The features passed to `ProtocolServer::new` are what INFO reports, so a board leaves out what it does not have.

**Interrupts.** The bus engine also runs in the chip's interrupts. Thus the port makes sure that the main loop and those interrupts never use it at the same time. osc-adapter-ch32 masks them during every main-loop call that takes the engine.

## Further reading

- The API docs, built with `cargo doc --open` from a project that depends on the crate. The `Endpoints` docs hold the full USB controller contract.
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

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
