"""Test diagnostic-only L4 hooks with real MAVLink/fake GAP, then compare OFF/ON builds."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "host-location-l4-tests"

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--mavlink", type=Path)
    args = parser.parse_args()
    compiler = shutil.which(args.cxx)
    if not compiler:
        parser.error("G++ must be on PATH or specified with --cxx.")
    candidates = list((ROOT / ".pio" / "libdeps").glob("*/c_library_v2"))
    mavlink = args.mavlink or (candidates[0] if candidates else None)
    if mavlink is None or not (mavlink / "ardupilotmega" / "mavlink.h").is_file():
        parser.error("Specify --mavlink pointing to installed MAVLink headers.")
    BUILD.mkdir(parents=True, exist_ok=True)
    sources = ["RidLocationL4Diagnostics.cpp", "RidSystemLocationPairing.cpp", "RidSystemPreparation.cpp",
               "RidTakeoffSnapshot.cpp", "MavlinkAdapter.cpp", "RidUtcEvidence.cpp", "RidSystemTimestampGate.cpp",
               "RidSystemMapper.cpp", "RidSystemEncoder.cpp", "RidBleBroadcaster.cpp", "RidLocationAgeMonitor.cpp",
               "RidBasicIdEncoder.cpp", "RidOperatorIdEncoder.cpp", "RidSelfIdEncoder.cpp", "RidLocationMapper.cpp", "RidLocationEncoder.cpp"]
    outputs, controls = [], []
    for flag in (0, 1):
        exe = BUILD / (f"location_l4_{flag}" + (".exe" if os.name == "nt" else ""))
        subprocess.run([compiler, "-std=c++11", "-O2", "-Wall", "-Wextra", "-Wno-address-of-packed-member",
                        f"-DRID_LOCATION_L4_DIAGNOSTIC={flag}", "-I", str(ROOT / "include"), "-I", str(mavlink),
                        str(ROOT / "tests" / "location_l4_diagnostics_tests.cpp"),
                        *[str(ROOT / "src" / s) for s in sources], "-o", str(exe)], check=True, timeout=120)
        for option in ([], ["--control"]):
            result = subprocess.run([str(exe), *option], cwd=ROOT, capture_output=True, text=True, timeout=30)
            output = result.stdout + result.stderr
            outputs.append(f"FLAG={flag} {option}\n{output}")
            print(output, end="", flush=True)
            if result.returncode:
                (BUILD / "results.txt").write_text("".join(outputs), encoding="utf-8")
                return result.returncode
            if option:
                controls.append(output)
        if flag == 1:
            example = subprocess.run([str(exe), "--example"], capture_output=True, text=True, check=True, timeout=30)
            decoder = [sys.executable, str(ROOT / "tests" / "decode_location_l4_trace.py")]
            decoded = subprocess.run(decoder, input=example.stdout, capture_output=True, text=True, timeout=30)
            if decoded.returncode or "kind=STOP_REQUEST" not in decoded.stdout or "ownRxAge=8" not in decoded.stdout:
                raise RuntimeError("L4 Serial chunk round-trip failed: " + decoded.stderr)
            lines = example.stdout.splitlines(keepends=True)
            index = next(i for i, line in enumerate(lines) if " @" in line and ":0/" not in line)
            del lines[index]
            incomplete = subprocess.run(decoder, input="".join(lines), capture_output=True, text=True, timeout=30)
            if incomplete.returncode != 1 or "INCOMPLETE L4" not in incomplete.stderr:
                raise RuntimeError("L4 decoder failed to report missing Serial data")
            missing_record = "".join(line for line in example.stdout.splitlines(keepends=True) if " @2:" not in line)
            incomplete = subprocess.run(decoder, input=missing_record, capture_output=True, text=True, timeout=30)
            if incomplete.returncode != 1 or "expected record 2" not in incomplete.stderr:
                raise RuntimeError("L4 decoder failed to report a missing complete output record")
            (BUILD / "example_decoded.txt").write_text(decoded.stdout, encoding="utf-8")
            outputs.append("PASS: bounded Serial chunk round-trip and missing-chunk detection\n")
    if controls[0] != controls[1]:
        outputs.append("FAIL: compile-time OFF/ON control output differs\n")
        (BUILD / "results.txt").write_text("".join(outputs), encoding="utf-8")
        print(outputs[-1], end="")
        return 1
    outputs.append("PASS: compile-time OFF/ON control fingerprints identical\n")
    (BUILD / "results.txt").write_text("".join(outputs), encoding="utf-8")
    print(outputs[-1], end="")
    return 0

if __name__ == "__main__":
    try:
        sys.exit(main())
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, RuntimeError) as error:
        print(f"FAIL: L4 host compilation/execution: {error}", file=sys.stderr)
        sys.exit(1)
