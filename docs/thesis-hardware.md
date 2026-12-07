# Thesis hardware

The onboard controller is a LILYGO T-Energy V1.0 ESP32-S3 board with an
18650 holder. The external 10 DOF sensor board supplies gyroscope and
accelerometer measurements. It also carries a magnetometer and a barometer.
The sensor PCB labels the gyroscope L3GD20. The reference firmware uses its
L3G4200D-compatible driver. The LSM303DLHC provides acceleration measurements.
The donor optical-flow sensor sits in its original mount under the frame.

| Onboard signal | ESP32-S3 pin | Role in the reference setup |
| --- | --- | --- |
| IMU SDA | GPIO18 | I²C data |
| IMU SCL | GPIO17 | I²C clock |
| FLOW UART RX | GPIO7 | Receive-only, 115200 baud |
| M1 | GPIO12 | Rear right, clockwise |
| M2 | GPIO13 | Front right, counterclockwise |
| M3 | GPIO21 | Rear left, counterclockwise |
| M4 | GPIO14 | Front left, clockwise |

Motor directions are viewed from above, with the nose pointing forward.
The donor ESCs and the onboard controller share the battery ground.
This table records the signal assignments shown in the thesis and the
[CLI snapshot](measurements/BTFL_cli_20261130_091739.txt).

The [transmitter bridge](../transmitter/README.md) is a separate ESP32 board.
The Pocket PPM signal goes to GPIO19 on that board.
