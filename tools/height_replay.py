"""Build/run the production height observer on host CSV data; no firmware upload."""
import argparse
import csv
import io
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
HEADER = "timestamp_us,pressure_pa,temperature_c,accel_x,accel_y,accel_z,q_w,q_x,q_y,q_z,gyro_x,gyro_y,gyro_z,imu_valid,baro_valid,armed"

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?")
    parser.add_argument("--output")
    parser.add_argument("--set", action="append", default=[], help="height_setting=value (host only)")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    directory = ROOT / ".pio" / "height-replay"
    directory.mkdir(parents=True, exist_ok=True)
    exe = directory / ("height_replay.exe" if os.name == "nt" else "height_replay")
    subprocess.run([os.environ.get("CXX", "g++"), "-std=c++14", "-O2", "-I" + str(ROOT / "lib/Espfc/src"), "-I" + str(ROOT / "lib/AHRS/src"), str(ROOT / "tools/height_replay.cpp"), "-o", str(exe)], check=True)
    if args.self_test:
        source = directory / "self-test.csv"
        with source.open("w", newline="") as stream:
            stream.write(HEADER + "\n")
            writer = csv.writer(stream)
            for i in range(1, 13001):
                pressure = 100000 + (4.43 if (i // 7) % 2 else -4.43) if i % 7 == 0 else ""
                writer.writerow([i * 5000, pressure, 20, 0, 0, 9.80665 + (0.05 if i > 1000 else 0), 1, 0, 0, 0, 0, 0, 0, 1, 1, 0])
        command = [str(exe), str(source)]
        first = subprocess.check_output(command)
        assert first == subprocess.check_output(command), "Nondeterministic replay"
        rows = list(csv.DictReader(io.StringIO(first.decode())))
        valid = [r for r in rows if r["valid"] == "1"]
        assert len(valid) > 1700
        assert max(abs(float(r["final_h"])) for r in valid) < 0.5
        assert max(abs(float(r["final_v"])) for r in valid) < 0.001
        for r in rows:
            assert abs(float(r["final_h"]) - float(r["predicted_h"]) - float(r["correction_h"])) < 1e-5
        source.write_text("bad header\n")
        assert subprocess.run(command, capture_output=True).returncode != 0
        print("Replay self-test passed: deterministic 65 s, bounded stationary height/velocity, equations, malformed-input rejection")
    else:
        if not args.input:
            parser.error("input CSV or --self-test required")
        if args.output:
            with open(args.output, "wb") as output:
                subprocess.run([str(exe), args.input, *args.set], stdout=output, check=True)
        else:
            subprocess.run([str(exe), args.input, *args.set], check=True)

if __name__ == "__main__":
    main()
