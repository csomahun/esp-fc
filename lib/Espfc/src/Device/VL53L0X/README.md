# Vendored VL53L0X initialization support

Upstream: https://github.com/pololu/vl53l0x-arduino/tree/1.3.1

The MIT license is retained in LICENSE.txt. Local adaptations:

- BusDevice pointer replaces TwoWire; no global Wire instance or bus setup.
- Low-level reads/writes detect errors and latch `io_error`; failed reads initialize
  the destination, and subsequent initialization operations fail closed.
- Initialization wait checks also terminate on a bus error.
- Existing upstream blocking range APIs are retained for provenance but are never
  used by ESP-FC. `../TofDevice.h` implements the runtime poll/read/clear sequence.

Device range status11 is checked independently. Full ST PAL sigma/DMax validation
is not implemented by this reduced driver. See docs/VL53L0X-HOVER.md for operating
limits, timing instrumentation and validation procedures.
