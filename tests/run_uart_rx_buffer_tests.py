"""Compile actual main.cpp UART setup with call-recording doubles; no device access."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'.pio/host-uart-rx-buffer-tests'
FLAG='RID_UART_RX_BUFFER_4096_EXPERIMENT'

def main():
    compiler=shutil.which(os.environ.get('CXX','g++'))
    if not compiler:raise RuntimeError('G++ is required')
    OUT.mkdir(parents=True,exist_ok=True)
    source=(ROOT/'src/main.cpp').read_text(encoding='utf-8-sig')
    start=source.index('#ifndef '+FLAG)
    end=source.index(';',source.index('static_assert(',start))+1
    setup=source[source.index('void setup()'):source.index('// LOOP',source.index('void setup()'))]
    pins='\n'.join(re.findall(r'static const int FC_(?:RX|TX)\s*=\s*\d+;',source))
    if len(pins.splitlines())!=2:raise RuntimeError('UART pin declarations not found')
    # No copied implementation: edits to the real setup/flag are exercised here.
    (OUT/'uart_rx_setup_under_test.h').write_text(source[start:end]+'\n'+pins+'\n'+setup,encoding='utf-8')
    reports=[]
    for mode,transport in [(None,0),(None,1),(0,1),(1,0),(1,1)]:
        exe=OUT/(f'uart_rx_{mode}_{transport}'+('.exe' if os.name=='nt' else ''))
        command=[compiler,'-std=c++11','-O2','-Wall','-Wextra','-DRID_BLE_LEGACY_ENABLED=1',
            '-DRID_LOCATION_L4_DIAGNOSTIC=0',f'-DRID_TRANSPORT_DIAGNOSTIC={transport}',
            f'-DEXPECT_EXPERIMENT={1 if mode==1 else 0}', '-I',str(OUT),
            str(ROOT/'tests/uart_rx_buffer_tests.cpp'),'-o',str(exe)]
        if mode is not None:command.insert(1,f'-D{FLAG}={mode}')
        subprocess.run(command,check=True,timeout=60)
        result=subprocess.run([str(exe)],capture_output=True,text=True,timeout=20)
        reports.append(result.stdout+result.stderr);print(reports[-1],end='',flush=True)
        (OUT/'results.txt').write_text(''.join(reports),encoding='utf-8')
        if result.returncode:return result.returncode
    invalid=subprocess.run([compiler,'-std=c++11',f'-D{FLAG}=2','-DEXPECT_EXPERIMENT=2',
        '-DRID_BLE_LEGACY_ENABLED=1','-DRID_LOCATION_L4_DIAGNOSTIC=0','-DRID_TRANSPORT_DIAGNOSTIC=0',
        '-I',str(OUT),'-fsyntax-only',str(ROOT/'tests/uart_rx_buffer_tests.cpp')],capture_output=True,text=True,timeout=60)
    if invalid.returncode==0 or 'UART RX experiment flag must be 0 or 1' not in invalid.stderr:
        raise RuntimeError('Invalid experiment flag was not rejected by the production flag check')
    print('PASS: default unchanged; 4096 before begin; API/driver failure diagnostics; independent transport flag; invalid opt-in rejected')
    return 0

if __name__=='__main__':
    try:sys.exit(main())
    except (RuntimeError,subprocess.SubprocessError) as error:
        print('FAIL:',error,file=sys.stderr);sys.exit(1)
