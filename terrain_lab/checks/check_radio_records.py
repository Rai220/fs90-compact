"""Trace the phone-owned firmware loop and compare every decoded field to the USB reference."""
import base64
import binascii
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
from check_control_cycle import ROOT,build_fixture
from usb import frame

def run():
    sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
    if not sdk.is_dir():sdk=ROOT/'checks/fixtures/ftservo'
    rows=[]
    with tempfile.TemporaryDirectory() as tmp:
        exe=build_fixture(Path(tmp),sdk)
        for mode in ['phone_capture','phone_capture_knee']:
            head,*lines=subprocess.check_output([exe,mode],text=True).splitlines()
            _,session,n,roll,pitch,edge,knee,group=head.split()
            packets=list(map(bytes.fromhex,lines))
            assert len(packets)==int(n) and all(len(p)==276 for p in packets)
            knee=int(knee)
            capture=dict(id=int(session),count=len(packets),first=0,open=0,edge=int(edge),knee=knee,group=int(group),
                         roll=float(roll),pitch=float(pitch),end='IMU/tilt')
            blocks=[base64.b64encode(b''.join(packets[i:i+16])).decode() for i in range(0,len(packets),16)]
            record=dict(format='terrain-radio-1',capture=capture,count=len(packets),blocks=blocks,
                        warnings=['Пример из программного стенда прошивки. Датчики и сервы воспроизведены на компьютере.'])
            js="""import fs from 'node:fs';import {decodeRadioTrace} from './src/radio-trace.mjs';
            const r=JSON.parse(fs.readFileSync(0,'utf8'));console.log(JSON.stringify(decodeRadioTrace(r)));
            for(const bad of [{...r,count:r.count-1},{...r,blocks:r.blocks.slice(1)},{...r,blocks:['AA==']}]) {
              let failed=false;try{decodeRadioTrace(bad);}catch{failed=true;}if(!failed)throw Error('accepted broken capture');}"""
            decoded=json.loads(subprocess.check_output(['node','--input-type=module','-e',js],input=json.dumps(record),text=True,cwd=ROOT/'lab'))
            for j,p in enumerate(packets):
                raw=p if knee else p[:268]
                line=('F3 ' if knee else 'F2 ')+raw.hex()+f'{binascii.crc_hqx(raw,0xffff):04x}'
                assert decoded['frames'][j]==frame(line,j),(mode,j)
            assert decoded['frames'][-1]['cutout']['reason']=='imu' and decoded['feedback_bus']=='single'
            rows.append(dict(mode=mode,frames=len(lines),fields_equal_usb=True))
            if knee:(ROOT/'checks/phone_example.json').write_text(json.dumps(record,ensure_ascii=False,separators=(',',':'))+'\n')
    files=['controller/src/main.cpp','controller/src/RadioNet.cpp','controller/include/RadioControl.h','controller/include/RadioTrace.h','controller/data/phone.html',
           'lab/radio.wasm','lab/src/phone-lab.mjs','lab/src/radio-trace.mjs','checks/fixtures/radio_cases.h','checks/phone_example.json']
    report=dict(physical_tests=0,ring_frames=128,record_limit=9000,captures=rows,sha256={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files})
    (ROOT/'checks/radio_control.json').write_text(json.dumps(report,indent=2)+'\n')
    print(rows)
if __name__=='__main__':run()
