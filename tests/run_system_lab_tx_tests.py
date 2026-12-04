"""B3: real production LAB authorization, compile-time barriers and GAP lifecycle."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
sys.dont_write_bytecode = True
from run_system_ble_scheduler_tests import SOURCES

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / '.pio' / 'host-system-lab-tx-tests'

def flags(lab, mode, opt, l4=0):
    return [f'-DRID_SYSTEM_LAB_POLICY={lab}', f'-DRID_SYSTEM_BLE_TX_MODE={mode}',
            f'-DRID_SYSTEM_BLE_LAB_TX_OPT_IN={opt}', f'-DRID_LOCATION_L4_DIAGNOSTIC={l4}']

def main():
    compiler = shutil.which(os.environ.get('CXX', 'g++'))
    mavlink = next((ROOT / '.pio' / 'libdeps').glob('*/c_library_v2'), None)
    if compiler is None or mavlink is None:
        raise RuntimeError('G++ and installed MAVLink headers are required')
    BUILD.mkdir(parents=True, exist_ok=True)
    invalid = [(0,2,0),(0,2,1),(1,2,0),(0,0,1),(1,0,1),(0,1,1),(1,1,1),
               (0,-1,0),(0,3,0),(1,255,1),(2,0,0),(1,2,2)]
    for lab,mode,opt in invalid:
        result = subprocess.run([compiler,'-std=c++11','-fsyntax-only',*flags(lab,mode,opt),
                                 '-I',str(ROOT/'include'),'-x','c++','-'],
                                input='#include "RidSystemConfig.h"\n',capture_output=True,text=True,timeout=30)
        if result.returncode == 0 or 'static assertion failed' not in result.stderr:
            raise RuntimeError(f'Invalid configuration not safely rejected: {lab}/{mode}/{opt}: {result.stderr}')
    print(f'PASS: {len(invalid)} expected-negative configuration compilation probes',flush=True)
    outputs = []
    for lab,mode,opt,l4 in [(0,0,0,0),(1,0,0,0),(0,1,0,0),(1,1,0,0),(1,2,1,0),(1,2,1,1)]:
        exe = BUILD / (f'system_lab_tx_{lab}_{mode}_{opt}_{l4}'+('.exe' if os.name=='nt' else ''))
        subprocess.run([compiler,'-std=c++11','-O2','-Wall','-Wextra','-Wno-address-of-packed-member',
                        '-DRID_SYSTEM_BLE_HOST_TEST=0',*flags(lab,mode,opt,l4),
                        '-I',str(ROOT/'include'),'-I',str(mavlink),str(ROOT/'tests'/'system_lab_tx_tests.cpp'),
                        *[str(ROOT/'src'/(s+'.cpp')) for s in SOURCES],'-o',str(exe)],check=True,timeout=180)
        result = subprocess.run([str(exe)],cwd=ROOT,capture_output=True,text=True,timeout=90)
        output = result.stdout + result.stderr
        print(output,end='',flush=True);outputs.append(output)
        (BUILD/'results.txt').write_text(''.join(outputs),encoding='utf-8')
        if result.returncode:
            return result.returncode
    print('PASS: all six production-provider configurations; MockSource disabled',flush=True)
    return 0

if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError,subprocess.CalledProcessError,subprocess.TimeoutExpired) as error:
        print(f'FAIL: System LAB TX: {error}',file=sys.stderr);sys.exit(1)
