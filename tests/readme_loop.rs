//! The README's main loop, for a port whose engine providers implement
//! `Providers` only: it builds whether or not a crate in the build turns on
//! the `instrument` feature.

#![allow(dead_code)]

use osc_adapter_core::pipe::{Identity, Pipe};
use osc_adapter_core::server::{AdapterRequest, ProtocolServer, Rails};
use osc_adapter_core::traits::Endpoints;
use osc_adapter_protocol::code::Features;
use osc_bus_controller::engine::BusController;
use osc_bus_controller::traits::Providers;

fn serve<E: Endpoints, P: Providers>(endpoints: E, bus: &mut BusController<P>, serial: &[u8]) -> ! {
    let identity = Identity {
        product: "my-adapter",
        serial,
        max_power_ma: 100,
    };
    let mut pipe = Pipe::new(endpoints, &identity);
    let mut server = ProtocolServer::new(
        Features::RAILS | Features::TINYBOOT,
        Rails {
            present: 0b01,
            boot: 0,
        },
    );
    loop {
        pipe.poll();
        if pipe.take_new_session() {
            server.reset_session(bus);
        }
        pipe.receive(|bytes, sink| {
            let taken = server.on_pipe(bytes, bus, sink);
            (taken, bus.held().map(|h| h.at..h.end()))
        });
        if let Some(AdapterRequest::SetRails { v3v3, v5 }) = server.take_adapter_request() {
            let _ = (v3v3, v5);
        }
        server.pump(bus, &mut pipe.sink());
        if pipe.can_send() {
            pipe.send_packet();
        }
    }
}
