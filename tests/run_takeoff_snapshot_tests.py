"""Run standalone takeoff snapshot tests without Arduino, Serial, MAVLink or BLE."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "host-takeoff-snapshot-tests"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    args = parser.parse_args()
    cxx = shutil.which(args.cxx)
    if not cxx:
        parser.error("G++ must be on PATH, or specify --cxx.")
    BUILD.mkdir(parents=True, exist_ok=True)
    exe = BUILD / ("takeoff_snapshot_tests.exe" if os.name == "nt" else "takeoff_snapshot_tests")
    subprocess.run([cxx, "-std=c++11", "-O2", "-Wall", "-Wextra", "-pedantic",
                    "-I", str(ROOT / "include"),
                    str(ROOT / "tests" / "takeoff_snapshot_tests.cpp"),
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
