"""Observe real MAVLink/adapter replay; compare default-OFF and independent ON builds."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'.pio/host-system-time-evidence-tests'

def main():
    compiler=shutil.which(os.environ.get('CXX','g++'))
    mavlink=next((ROOT/'.pio/libdeps').glob('*/c_library_v2'),None)
    if compiler is None or mavlink is None:raise RuntimeError('G++ and installed MAVLink headers are required')
    OUT.mkdir(parents=True,exist_ok=True)
    probe=subprocess.run([compiler,'-std=c++11','-E','-P','-I',str(ROOT/'include'),'-x','c++','-'],
        input='#include "RidSystemTimeEvidenceDiagnostics.h"\nstatic_assert(RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC==0,"default off");',
        capture_output=True,text=True,check=True)
    if 'class RidSystemTimeEvidenceDiagnostics' in probe.stdout:raise RuntimeError('Default OFF includes observer')
    reports=[];fingerprints=[]
    for flag,others in [(None,0),(0,1),(1,0),(1,1)]:
        expected=flag or 0;exe=OUT/(f'time_evidence_{flag}_{others}'+('.exe' if os.name=='nt' else ''))
        command=[compiler,'-std=c++11','-O2','-Wall','-Wextra','-Wno-address-of-packed-member','-ftrapv',
            f'-DEXPECT_DIAGNOSTIC={expected}',f'-DRID_LOCATION_L4_DIAGNOSTIC={others}',
            f'-DRID_TRANSPORT_DIAGNOSTIC={others}',f'-DRID_UART_RX_BUFFER_4096_EXPERIMENT={others}',
            '-I',str(ROOT/'include'),'-I',str(mavlink),str(ROOT/'tests/system_time_evidence_diagnostics_tests.cpp'),
            *[str(ROOT/'src'/(s+'.cpp')) for s in ['RidSystemTimeEvidenceDiagnostics','MavlinkAdapter',
                'RidUtcEvidence','RidLocationAgeMonitor','RidLocationMapper','RidLocationEncoder']],'-o',str(exe)]
        if flag is not None:command.insert(1,f'-DRID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC={flag}')
        subprocess.run(command,check=True,timeout=180)
        r=subprocess.run([str(exe)],capture_output=True,text=True,timeout=30)
        reports.append(r.stdout+r.stderr);print(reports[-1],end='',flush=True)
        (OUT/'results.txt').write_text(''.join(reports),encoding='utf-8')
        if r.returncode:return r.returncode
        fingerprints.append(re.search(r'^CONTROL (\d+)$',r.stdout,re.M).group(1))
    if len(set(fingerprints))!=1:raise RuntimeError('Observer changed production replay fingerprint')
    print('PASS: default OFF; independent flags; identical production replay; raw fields, progression, reset/wrap/overflow, frozen bounded reports')
    return 0

if __name__=='__main__':
    try:sys.exit(main())
    except (RuntimeError,subprocess.SubprocessError) as error:print('FAIL:',error,file=sys.stderr);sys.exit(1)
