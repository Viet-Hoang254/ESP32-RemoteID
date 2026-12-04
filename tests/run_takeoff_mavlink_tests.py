"""Run the actual MAVLink adapter/takeoff bridge/tracker on the host; no UART or radio."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "host-takeoff-mavlink-tests"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--mavlink", type=Path)
    args = parser.parse_args()
    cxx = shutil.which(args.cxx)
    if not cxx:
        parser.error("G++ must be on PATH, or specify --cxx.")
    mavlink = args.mavlink
    if mavlink is None:
        candidates = list((ROOT / ".pio" / "libdeps").glob("*/c_library_v2"))
        if not candidates:
            parser.error("Specify --mavlink pointing to the MAVLink C headers.")
        mavlink = candidates[0]
    if not (mavlink / "ardupilotmega" / "mavlink.h").is_file():
        parser.error("MAVLink ardupilotmega/mavlink.h not found.")
    BUILD.mkdir(parents=True, exist_ok=True)
    exe = BUILD / ("takeoff_mavlink_tests.exe" if os.name == "nt" else "takeoff_mavlink_tests")
    subprocess.run([cxx, "-std=c++11", "-O2", "-Wall", "-Wextra", "-Wno-address-of-packed-member",
                    "-I", str(ROOT / "include"), "-I", str(mavlink),
                    str(ROOT / "tests" / "takeoff_mavlink_tests.cpp"),
                    str(ROOT / "src" / "MavlinkAdapter.cpp"),
                    str(ROOT / "src" / "RidUtcEvidence.cpp"),
                    str(ROOT / "src" / "RidTakeoffSnapshot.cpp"),
                    "-o", str(exe)], check=True, timeout=120)
    result = subprocess.run([str(exe)], cwd=ROOT, capture_output=True, text=True, timeout=30)
    output = result.stdout + result.stderr
    (BUILD / "results.txt").write_text(output, encoding="utf-8")
    print(output, end="")
    return result.returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print(f"FAIL: host compilation/execution: {error}", file=sys.stderr)
        sys.exit(1)
