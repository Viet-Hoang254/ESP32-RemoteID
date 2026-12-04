"""Run L4-B event-scoped production BLE tests with diagnostics OFF and ON."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "host-location-l4b-tests"

def main():
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    mavlink = next((ROOT / ".pio" / "libdeps").glob("*/c_library_v2"), None)
    if compiler is None or mavlink is None:
        raise RuntimeError("G++ and installed MAVLink headers are required")
    sources = ["RidLocationL4Diagnostics", "RidSystemLocationPairing", "RidSystemPreparation", "RidTakeoffSnapshot",
               "MavlinkAdapter", "RidUtcEvidence", "RidSystemTimestampGate", "RidSystemMapper", "RidSystemEncoder",
               "RidBleBroadcaster", "RidLocationAgeMonitor", "RidBasicIdEncoder", "RidOperatorIdEncoder", "RidSelfIdEncoder",
               "RidLocationMapper", "RidLocationEncoder"]
    BUILD.mkdir(parents=True, exist_ok=True)
    hashes, outputs = [], []
    for flag in (0, 1):
        exe = BUILD / (f"location_l4b_{flag}" + (".exe" if os.name == "nt" else ""))
        subprocess.run([compiler, "-std=c++11", "-O2", "-Wall", "-Wextra", "-Wno-address-of-packed-member",
                        f"-DRID_LOCATION_L4_DIAGNOSTIC={flag}", "-I", str(ROOT / "include"), "-I", str(mavlink),
                        str(ROOT / "tests" / "location_l4b_tests.cpp"),
                        *[str(ROOT / "src" / (s + ".cpp")) for s in sources], "-o", str(exe)], check=True, timeout=180)
        result = subprocess.run([str(exe)], cwd=ROOT, capture_output=True, text=True, timeout=30)
        output = result.stdout + result.stderr
        print(f"FLAG={flag}\n{output}", end="", flush=True)
        outputs.append(f"FLAG={flag}\n{output}")
        (BUILD / "results.txt").write_text("".join(outputs), encoding="utf-8")
        if result.returncode:
            return result.returncode
        hashes.append(re.search(r"^CONTROL (\d+)$", output, re.M).group(1))
    if hashes[0] != hashes[1]:
        raise RuntimeError("OFF/ON production control fingerprints differ")
    print("PASS: diagnostic OFF/ON functional fingerprints match")
    return 0

if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print(f"FAIL: L4-B host tests: {error}", file=sys.stderr)
        sys.exit(1)
