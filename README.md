# ESP-FC donor quadcopter

This thesis project adapts [ESP-FC](https://github.com/rtlopez/esp-fc) to an
i5 Pro donor quadcopter. The onboard ESP32-S3 runs the flight controller with
the donor motors and ESCs. A separate ESP32-WROOM bridge decodes PPM from
a RadioMaster Pocket and forwards eight channels over ESP-NOW.

Development started with PWM motor control and integration of the external IMU.
Later iterations added optical-flow acquisition, tested laser and ultrasonic
height inputs, and evaluated direct and velocity PI correction. The thesis
reference uses scalar `FLOW_PI` with altitude hold disabled. Drift remained in
the flight trials.

## Build and verification

Run the onboard build and native tests from the repository root with PlatformIO.

```sh
pio run -e esp32s3
pio test -c test/all_native.ini -e native
```

- [Transmitter bridge](transmitter/README.md) contains the separate ESP32-WROOM project.
- [Reference hardware](docs/thesis-hardware.md) records the board, sensor connections and motor mapping.
- [FLOW_PI design note](docs/analysis/FLOW-IMAGE-PI.md) describes the reference control mode.
- [Measurements and configuration](docs/measurements/README.md) identifies the selected logs and CLI snapshot.

The [thesis firmware source](https://github.com/csomahun/esp-fc/commit/b964d71510a55f0cc185789ad68a84b0dcd588c9)
is pinned at `b964d71`. The [upstream documentation](https://github.com/rtlopez/esp-fc/tree/105df62/docs)
covers the general ESP-FC CLI and setup.
