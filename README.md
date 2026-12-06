# osc-adapter-core

osc-adapter-core is the chip-independent part of an OSC USB adapter. It holds the link server, which turns the records of [osc-adapter-link](https://github.com/OpenServoCore/osc-adapter-link) into commands for the bus engine of [osc-bus-controller](https://github.com/OpenServoCore/osc-bus-controller) and back, the USB pipe that carries those records, and the activity LED. A chip crate such as [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32) supplies the providers. The crate is `no_std`, allocation-free and sans-io. It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Getting started

```toml
[dependencies]
osc-adapter-core = { git = "https://github.com/OpenServoCore/osc-adapter-core", branch = "main" }
```

The `bench` feature adds the instrument requests of the link: raw wire operations, edge capture and a request that makes the adapter panic.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
