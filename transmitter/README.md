# RadioMaster Pocket transmitter bridge

This Arduino program runs on a separate ESP32-WROOM board. It reads the
RadioMaster Pocket trainer jack PPM signal on GPIO19 and forwards eight
channels to the onboard receiver via `espnow-rclink`. The Pocket uses
`Slave/Jack` mode and shares signal ground with the bridge. The bridge stops
sending RC updates after 100 ms without a valid PPM frame.

Build from the repository root with PlatformIO.

```sh
pio run -d transmitter
```

The build uses the `esp32dev` target. The USB serial monitor runs at 115200 baud.
The source is in [Kontroller.cpp](src/Kontroller.cpp).
