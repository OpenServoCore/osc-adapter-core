# Changelog

## Unreleased

The first release.

- The protocol server, which parses request records from the USB pipe, drives the bus engine of `osc-bus-controller` and writes the response records, with sessions, the osc and tinyboot bus modes and the adapter requests (INFO, rails, the hand-off to the IAP loader).
- The protocol server keeps each adapter request it answers until the chip takes it. The DONE of an accepted ADAPTER_IAP is the last record of the session: the server ignores the bytes behind it, as after a framing breach.
- The USB pipe over an `Endpoints` interface. It is a high-speed vendor device with MS OS 2.0 descriptors, and it keeps the sessions and the IN queue. The protocol server builds each response record in a slot of the queue. A request is taken only once the queue has a slot for its answer, so a packet of many requests is answered in full. The endpoint sends each IN packet straight from the queue's storage, and it writes each OUT packet into a request buffer where the protocol server parses the requests. The pipe writes no packet over a frame still on the wire.
- CLEAR_FEATURE(ENDPOINT_HALT) on a bulk endpoint puts its data toggle back to DATA0 in the endpoint's register as well as in the pipe.
- SET_CONFIGURATION(0) closes the bulk pair and ends the session, as a bus reset does. A later SET_CONFIGURATION(1) opens the pair on DATA0.
- A host-to-device control request with a nonzero wLength is stalled before it acts, since no request of the pipe has an OUT data stage.
- The activity LED, which lights for a short stretch on each USB packet in either direction.
- The board supplies its USB power draw (`Identity::max_power_ma`, bMaxPower), its serial number as bytes (`Identity::serial`) and its target rails with their state at boot (`Rails`, passed to `ProtocolServer::new`). A rail the board lacks reads 0 in a RAILS result and is never turned on.
- `Endpoints::HIGH_SPEED_CAPABLE`, `Endpoints::PACKET_ALIGN` and `Endpoints::set_address` describe the controller, and the `Endpoints` docs list what a port's USB controller has to provide.
- A refused SET_BUS or WIRE_BAUD rate is answered with `BAD_RATE`, and the rate in force stays.
- The protocol server copies each reply payload from the receive ring straight into its FRAME record. A payload that the ring overran before the copy sends no FRAME, and the exchange result counts it in `laps` and not in `frames`. The FRAMEs of a stream or a collect are numbered as they are sent, so a lost one leaves no gap in `slot`.
- `records::REQUEST_BUFFER_LEN` is the length of the request buffer, which the port's frame store gives as `FrameStore::LEN`.
- The IN queue is a `dma_buffers::queue::Queue`. `RecordSink::record` takes a closure that builds one record in the room the queue reserves.
- The `instrument` feature, with the instrument requests (raw wire operations, edge capture and ADAPTER_PANIC). It only adds items: `ProtocolServer::on_pipe_instrumented` serves the instrument requests for an engine whose providers implement `osc_bus_controller::traits::InstrumentProviders`, and INFO then reports the INSTRUMENT feature. `on_pipe` takes any `Providers` and answers the instrument requests UNSUPPORTED. `server::DRAIN_MAX` caps the entries of one edge drain.
- The records, their builders and parsers and the USB identity come from `osc-adapter-protocol`, version 1 of the OSC adapter protocol. INFO starts with the protocol version. OSC_EXCHANGE carries `id inst payload`, and a telemetry burst is its own request, OSC_STREAM. A request on `seq` 0xFFFF is a framing breach, and a bus event that no request owns sends no record. SET_BUS with a bus mode the adapter does not have answers UNSUPPORTED, and WIRE_BAUD below 9600 answers BAD_RATE. The USB interface is class `FF/4F/00` with the string "OSC adapter protocol".
