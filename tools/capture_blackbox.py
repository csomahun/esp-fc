#!/usr/bin/env python3
"""Receive ESP-FC Blackbox UART bytes without sending commands or flashing."""
import argparse
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='External USB-UART bridge, e.g. COM8')
    parser.add_argument('--baud', type=int, default=460800)
    parser.add_argument('--seconds', type=float, default=120)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.seconds <= 0 or args.baud <= 0:
        parser.error('seconds and baud must be positive')
    # Import after argument parsing so --help works without optional pyserial.
    import serial
    received = 0
    port = serial.Serial(port=None, baudrate=args.baud, timeout=0.1)
    port.dtr = False
    port.rts = False
    port.port = args.port
    # Exclusive creation prevents overwriting an earlier flight recording.
    with args.output.open('xb') as output:
        try:
            port.open()
            print('Recording RX only. Start before powering/arming the aircraft. Ctrl-C stops reception.')
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                data = port.read(min(max(port.in_waiting, 1), 65536))
                if data:
                    output.write(data)
                    received += len(data)
        except KeyboardInterrupt:
            pass
        finally:
            port.close()
    print(f'Saved {received} bytes to {args.output}')
    if received == 0:
        print('No data received: verify port, baud, wiring, Blackbox configuration and arming/log mode.')


if __name__ == '__main__':
    main()
