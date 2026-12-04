"""Actual System provider/ACK behavior under safe defaults and deliberate LAB/STRICT opt-ins."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "host-system-ble-provider-tests"

def main():
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    mavlink = next((ROOT / ".pio" / "libdeps").glob("*/c_library_v2"), None)
    if compiler is None or mavlink is None:
        raise RuntimeError("G++ and installed MAVLink headers are required")
    sources = ["RidSystemBleProvider", "RidSystemLocationPairing", "RidSystemPreparation", "RidTakeoffSnapshot",
               "MavlinkAdapter", "RidUtcEvidence", "RidSystemTimestampGate", "RidSystemMapper", "RidSystemEncoder",
               "RidBleBroadcaster", "RidLocationAgeMonitor", "RidBasicIdEncoder", "RidOperatorIdEncoder", "RidSelfIdEncoder",
               "RidLocationMapper", "RidLocationEncoder"]
    BUILD.mkdir(parents=True, exist_ok=True)
    outputs = []
    for lab, tx in [(0, 0), (0, 1), (1, 0), (1, 1)]:
        exe = BUILD / (f"system_ble_provider_{lab}_{tx}" + (".exe" if os.name == "nt" else ""))
        flags = [] if (lab, tx) == (0, 0) else [f"-DRID_SYSTEM_LAB_POLICY={lab}", f"-DRID_SYSTEM_BLE_TX_MODE={tx}"]
        subprocess.run([compiler, "-std=c++11", "-O2", "-Wall", "-Wextra", "-Wno-address-of-packed-member", *flags,
                        "-I", str(ROOT / "include"), "-I", str(mavlink), str(ROOT / "tests" / "system_ble_provider_tests.cpp"),
                        *[str(ROOT / "src" / (s + ".cpp")) for s in sources], "-o", str(exe)], check=True, timeout=180)
        result = subprocess.run([str(exe)], cwd=ROOT, capture_output=True, text=True, timeout=30)
        output = result.stdout + result.stderr
        print(output, end="", flush=True); outputs.append(output)
        (BUILD / "results.txt").write_text("".join(outputs), encoding="utf-8")
        if result.returncode:
            return result.returncode
    return 0

if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print(f"FAIL: System BLE provider tests: {error}", file=sys.stderr)
        sys.exit(1)
