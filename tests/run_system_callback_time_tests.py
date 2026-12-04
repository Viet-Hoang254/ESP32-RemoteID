"""B1: actual Pairing/Provider with one shared processing clock; System mock stays host-only."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
sys.dont_write_bytecode=True
from run_system_ble_scheduler_tests import SOURCES

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'.pio'/'host-system-callback-time-tests'

def main():
    compiler=shutil.which(os.environ.get('CXX','g++'))
    mavlink=next((ROOT/'.pio'/'libdeps').glob('*/c_library_v2'),None)
    if compiler is None or mavlink is None:raise RuntimeError('G++ and installed MAVLink headers are required')
    BUILD.mkdir(parents=True,exist_ok=True);outputs=[];controls=[]
    for lab,l4 in ((0,0),(0,1),(1,0),(1,1)):
        exe=BUILD/(f'system_callback_time_{lab}_{l4}'+('.exe' if os.name=='nt' else ''))
        subprocess.run([compiler,'-std=c++11','-O2','-Wall','-Wextra','-Wno-address-of-packed-member',
                        '-DRID_SYSTEM_BLE_HOST_TEST=1','-DRID_SYSTEM_BLE_TX_MODE=0',f'-DRID_SYSTEM_LAB_POLICY={lab}',
                        f'-DRID_LOCATION_L4_DIAGNOSTIC={l4}','-I',str(ROOT/'include'),'-I',str(mavlink),
                        str(ROOT/'tests'/'system_callback_time_tests.cpp'),*[str(ROOT/'src'/(s+'.cpp')) for s in SOURCES],'-o',str(exe)],
                       check=True,timeout=180)
        result=subprocess.run([str(exe)],cwd=ROOT,capture_output=True,text=True,timeout=90)
        output=result.stdout+result.stderr;print(output,end='',flush=True);outputs.append(output)
        (BUILD/'results.txt').write_text(''.join(outputs),encoding='utf-8')
        if result.returncode:return result.returncode
        controls.append(re.findall(r'^B1_CONTROL.*$',output,re.M))
    if any(c!=controls[0] for c in controls):raise RuntimeError('STRICT/LAB or L4 configuration changed functional fingerprints')
    print('PASS: four STRICT/LAB preparation and L4 configurations retain TX OFF and identical fingerprints')
    return 0

if __name__=='__main__':
    try:sys.exit(main())
    except (RuntimeError,subprocess.CalledProcessError,subprocess.TimeoutExpired) as error:
        print(f'FAIL: System callback time: {error}',file=sys.stderr);sys.exit(1)
