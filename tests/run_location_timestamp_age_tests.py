"""Run Location timing regressions, retaining nonzero failures for known defects.

Only host-test artifacts under .pio/host-location-timestamp-age-tests are written.
No firmware build/upload, serial access, network calls or production edits occur.
"""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "host-location-timestamp-age-tests"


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
            parser.error("Specify --mavlink pointing to the installed MAVLink headers.")
        mavlink = candidates[0]
    if not (mavlink / "ardupilotmega" / "mavlink.h").is_file():
        parser.error("MAVLink ardupilotmega/mavlink.h not found.")
    BUILD.mkdir(parents=True, exist_ok=True)
    exe = BUILD / ("location_timestamp_age_tests.exe" if os.name == "nt" else "location_timestamp_age_tests")
    sources = ("MavlinkAdapter.cpp", "RidUtcEvidence.cpp", "RidLocationAgeMonitor.cpp",
               "RidLocationMapper.cpp", "RidLocationEncoder.cpp")
    # Trap signed overflow in the real linked adapter, not a test reimplementation.
    # This is ONLY a host-test compiler flag; platformio.ini remains unchanged.
    subprocess.run([cxx, "-std=c++11", "-O2", "-Wall", "-Wextra", "-ftrapv",
                    "-Wno-address-of-packed-member", "-I", str(ROOT / "include"), "-I", str(mavlink),
                    str(ROOT / "tests" / "location_timestamp_age_tests.cpp"),
                    *[str(ROOT / "src" / source) for source in sources], "-o", str(exe)],
                   check=True, timeout=120)
    reports = []
    failed = False
    # Each overflow probe is a separate process, so one trap cannot hide the
    # other boundary or the ordinary safety failures. Never convert a trap or
    # a known-defect assertion into a passing/ignored expected failure.
    for option in (None, "--overflow-add", "--overflow-subtract"):
        command = [str(exe)] + ([option] if option else [])
        label = option or "ordinary cases"
        try:
            result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=30)
            output = result.stdout + result.stderr
            failed |= result.returncode != 0
            if result.returncode != 0:
                output += f"FAILED process [{label}]: exit={result.returncode}"
                if "PROBE before" in output and "Location timestamp/age:" not in output:
                    output += " (terminated during -ftrapv boundary probe; no wrapped result asserted)"
                output += "\n"
        except subprocess.TimeoutExpired as error:
            output = f"UNEXPECTED FAIL process [{label}]: timed out after {error.timeout} seconds\n"
            failed = True
        reports.append(output)
        print(output, end="", flush=True)
    (BUILD / "results.txt").write_text("".join(reports), encoding="utf-8")
    print("OVERALL: FAILED (known defects are not waived)" if failed else "OVERALL: PASS")
    return 1 if failed else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print(f"UNEXPECTED FAIL: host compilation: {error}", file=sys.stderr)
        sys.exit(2)
