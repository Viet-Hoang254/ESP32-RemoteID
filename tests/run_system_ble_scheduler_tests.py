"""Exercise production System scheduling with a host-only, real-evidence mock."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'.pio'/'host-system-ble-scheduler-tests'
SOURCES=['RidSystemBleProvider','RidSystemLocationPairing','RidSystemPreparation','RidTakeoffSnapshot',
         'MavlinkAdapter','RidUtcEvidence','RidSystemTimestampGate','RidSystemMapper','RidSystemEncoder',
         'RidBleBroadcaster','RidLocationAgeMonitor','RidBasicIdEncoder','RidOperatorIdEncoder','RidSelfIdEncoder',
         'RidLocationMapper','RidLocationEncoder','RidLocationL4Diagnostics']

def main():
    compiler=shutil.which(os.environ.get('CXX','g++'))
    mavlink=next((ROOT/'.pio'/'libdeps').glob('*/c_library_v2'),None)
    if compiler is None or mavlink is None:
        raise RuntimeError('G++ and installed MAVLink headers are required')
    BUILD.mkdir(parents=True,exist_ok=True)
    outputs=[]
    probes=[
        (['-DRID_SYSTEM_BLE_HOST_TEST=1','-DARDUINO_ARCH_ESP32=1'], '#include "RidBleBroadcaster.h"\n', 'must never be compiled'),
        ([], '#include "RidBleBroadcaster.h"\nvoid probe(RidBleBroadcaster& b,RidSystemBleSource* s){b.setSystemTestSource(s);}\n', 'setSystemTestSource'),
        ([], '#include "RidSystemBleProvider.h"\nclass Unsafe:public RidSystemBleProvider {};\n', 'final'),
        ([], '#include "RidBleBroadcaster.h"\nvoid probe(RidSystemBleSource& s,const RidSystemBleToken& t,const RidSystemBleContext& c,uint8_t* p){RidBleLegacyFrame::encodeSystem(s,t,c,0,0,p,31);}\n', 'private')]
    for flags,source,expected in probes:
        result=subprocess.run([compiler,'-std=c++11','-fsyntax-only',*flags,'-I',str(ROOT/'include'),'-x','c++','-'],
                              input=source,capture_output=True,text=True,timeout=30)
        if result.returncode==0 or expected not in result.stderr:
            raise RuntimeError('Compile-time firmware/mock/framing barrier failed: '+result.stderr)
    print('PASS: four negative compile probes preserve firmware/mock/framing barriers',flush=True)
    for flag in (0,1):
        exe=BUILD/(f'system_ble_scheduler_{flag}'+('.exe' if os.name=='nt' else ''))
        subprocess.run([compiler,'-std=c++11','-O2','-Wall','-Wextra','-Wno-address-of-packed-member',
                        '-DRID_SYSTEM_BLE_HOST_TEST=1',f'-DRID_LOCATION_L4_DIAGNOSTIC={flag}',
                        '-I',str(ROOT/'include'),'-I',str(mavlink),
                        str(ROOT/'tests'/'system_ble_scheduler_tests.cpp'),
                        *[str(ROOT/'src'/(s+'.cpp')) for s in SOURCES],'-o',str(exe)],check=True,timeout=180)
        result=subprocess.run([str(exe)],cwd=ROOT,capture_output=True,text=True,timeout=60)
        output=f'L4_DIAGNOSTIC={flag}\n'+result.stdout+result.stderr
        print(output,end='',flush=True);outputs.append(output)
        (BUILD/'results.txt').write_text(''.join(outputs),encoding='utf-8')
        if result.returncode:return result.returncode
    return 0

if __name__=='__main__':
    try:sys.exit(main())
    except (RuntimeError,subprocess.CalledProcessError,subprocess.TimeoutExpired) as error:
        print(f'FAIL: System scheduler: {error}',file=sys.stderr);sys.exit(1)
