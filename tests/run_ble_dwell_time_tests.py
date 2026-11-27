"""B4B callback/dwell coherence using the production System provider (no MockSource)."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
sys.dont_write_bytecode = True
from run_system_ble_scheduler_tests import SOURCES

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'.pio'/'host-ble-dwell-time-tests'
def main():
    compiler=shutil.which(os.environ.get('CXX','g++'))
    mavlink=next((ROOT/'.pio'/'libdeps').glob('*/c_library_v2'),None)
    if compiler is None or mavlink is None:raise RuntimeError('G++ and installed MAVLink headers are required')
    BUILD.mkdir(parents=True,exist_ok=True);outputs=[]
    for lab,mode,opt,l4 in [(0,0,0,0),(1,0,0,0),(1,2,1,0),(1,2,1,1)]:
        exe=BUILD/(f'ble_dwell_time_{lab}_{mode}_{l4}'+('.exe' if os.name=='nt' else ''))
        subprocess.run([compiler,'-std=c++11','-O2','-Wall','-Wextra','-Wno-address-of-packed-member',
                        '-DRID_SYSTEM_BLE_HOST_TEST=0',f'-DRID_SYSTEM_LAB_POLICY={lab}',f'-DRID_SYSTEM_BLE_TX_MODE={mode}',
                        f'-DRID_SYSTEM_BLE_LAB_TX_OPT_IN={opt}',f'-DRID_LOCATION_L4_DIAGNOSTIC={l4}',
                        '-I',str(ROOT/'include'),'-I',str(mavlink),str(ROOT/'tests'/'ble_dwell_time_tests.cpp'),
                        *[str(ROOT/'src'/(s+'.cpp')) for s in SOURCES],'-o',str(exe)],check=True,timeout=180)
        result=subprocess.run([str(exe)],cwd=ROOT,capture_output=True,text=True,timeout=90)
        out=result.stdout+result.stderr;print(out,end='',flush=True);outputs.append(out)
        (BUILD/'results.txt').write_text(''.join(outputs),encoding='utf-8')
        if result.returncode:return result.returncode
    print('PASS: four B4B production-provider configurations',flush=True)
    return 0
if __name__=='__main__':
    try:sys.exit(main())
    except (RuntimeError,subprocess.CalledProcessError,subprocess.TimeoutExpired) as error:
        print(f'FAIL: BLE dwell time: {error}',file=sys.stderr);sys.exit(1)
