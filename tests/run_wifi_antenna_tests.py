"""Test Wi-Fi Beacon / Wi-Fi NAN Antenna framing and Message Pack broadcast against OpenDroneID Core C."""

import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "host-wifi-antenna-tests"


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    cxx = shutil.which(os.environ.get("CXX", "g++"))
    if not cc or not cxx:
        raise RuntimeError("GCC/G++ must be on PATH")
    BUILD.mkdir(parents=True, exist_ok=True)
    reference = ROOT / "tests" / "reference" / "opendroneid"
    obj = BUILD / "opendroneid.o"
    exe = BUILD / ("wifi_antenna_tests.exe" if os.name == "nt" else "wifi_antenna_tests")
    subprocess.run([cc, "-std=c11", "-O2", "-DODID_DISABLE_PRINTF", "-I", str(reference),
                    "-c", str(reference / "opendroneid.c"), "-o", str(obj)], check=True, timeout=120)
    sources = [
        "RidWifiBroadcaster.cpp", "RidWifiFrameBuilder.cpp", "RidMessagePackEncoder.cpp",
        "RidBasicIdEncoder.cpp", "RidLocationMapper.cpp", "RidLocationEncoder.cpp",
        "RidLocationAgeMonitor.cpp", "RidOperatorIdEncoder.cpp", "RidSelfIdEncoder.cpp",
        "RidAuthEncoder.cpp", "RidAuthProvider.cpp"
    ]
    subprocess.run([cxx, "-std=c++11", "-O2", "-Wall", "-Wextra", "-pedantic",
                    "-I", str(ROOT / "include"), "-I", str(reference),
                    str(ROOT / "tests" / "wifi_antenna_tests.cpp"),
                    *[str(ROOT / "src" / s) for s in sources], str(obj),
                    "-o", str(exe)], check=True, timeout=120)
    result = subprocess.run([str(exe)], cwd=ROOT, capture_output=True, text=True, timeout=30)
    output = result.stdout + result.stderr
    (BUILD / "results.txt").write_text(output, encoding="utf-8")
    print(output, end="")
    return result.returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        sys.exit(1)
