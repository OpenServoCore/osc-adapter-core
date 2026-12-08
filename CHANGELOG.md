# Changelog

## Unreleased

The first release. It serves version 1 of the OSC adapter protocol.

- `server::ProtocolServer`: the adapter's side of the protocol over the bus engine of `osc-bus-controller`, with sessions, the osc and tinyboot bus modes, INFO and the adapter requests (power rails, the hand-off to the adapter's update loader).
- `pipe::Pipe`: a USB 2.0 vendor device with one bulk pair at high or full speed and MS OS 2.0 descriptors for WinUSB, over the `traits::Endpoints` interface of the chip's USB controller.
- `led::Led`: the activity LED over the `traits::DigitalOut` interface.
- The `instrument` feature: the instrument requests (raw wire operations, edge capture, ADAPTER_PANIC), served by `ProtocolServer::on_pipe_instrumented`.
