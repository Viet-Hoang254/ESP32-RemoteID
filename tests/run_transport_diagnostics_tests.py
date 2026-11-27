"""Focused, firmware-independent observer/cause tests; default OFF and L4 independence."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'.pio/host-transport-diagnostics-tests'

def main():
    compiler=shutil.which(os.environ.get('CXX','g++'))
    if not compiler:raise RuntimeError('G++ is required')
    OUT.mkdir(parents=True,exist_ok=True)
    probe=subprocess.run([compiler,'-std=c++11','-E','-P','-I',str(ROOT/'include'),'-x','c++','-'],
        input='#include "RidTransportDiagnostics.h"\nstatic_assert(RID_TRANSPORT_DIAGNOSTIC==0,"default off");\n',
        capture_output=True,text=True,check=True)
    if 'class RidTransportDiagnostics' in probe.stdout:raise RuntimeError('Default OFF still includes observer implementation')
    outputs=[]
    for enabled,l4 in [(0,0),(0,1),(1,0),(1,1)]:
        exe=OUT/(f'transport_{enabled}_{l4}'+('.exe' if os.name=='nt' else ''))
        subprocess.run([compiler,'-std=c++11','-O2','-Wall','-Wextra',
            f'-DRID_TRANSPORT_DIAGNOSTIC={enabled}',f'-DRID_LOCATION_L4_DIAGNOSTIC={l4}',
            '-I',str(ROOT/'include'),str(ROOT/'tests/transport_diagnostics_tests.cpp'),
            *[str(ROOT/'src'/(name+'.cpp')) for name in ['RidLocationL4Diagnostics','RidLocationAgeMonitor']],
            '-o',str(exe)],check=True,timeout=90)
        r=subprocess.run([str(exe)],capture_output=True,text=True,timeout=30)
        output=r.stdout+r.stderr;outputs.append(output);print(output,end='',flush=True)
        (OUT/'results.txt').write_text(''.join(outputs),encoding='utf-8')
        if r.returncode:return r.returncode
    print('PASS: default OFF, four independent diagnostic/L4 configurations, event721, reset/wrap/saturation, frozen causes')
    return 0
if __name__=='__main__':
    try:sys.exit(main())
    except (RuntimeError,subprocess.SubprocessError) as e:print('FAIL:',e,file=sys.stderr);sys.exit(1)
