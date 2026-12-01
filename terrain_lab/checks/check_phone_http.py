"""Serve the ESP32's actual HTTP callbacks through loopback, with its SDK, radio and servos substituted."""
import json
import re
import hashlib
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

def build(tmp):
    fixtures=ROOT/'checks/fixtures';inc=ROOT/'controller/include'
    sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
    if not sdk.exists():sdk=fixtures/'ftservo'
    for n in ['Arduino','WiFi','Wire','Preferences','SCServo','VL53L4CD','esp_http_server','esp_system']:
        (tmp/(n+'.h')).write_text('#include "ControlIOFixture.h"\n')
    segment='.section __TEXT,__const' if sys.platform=='darwin' else '.section .rodata'
    (tmp/'page.S').write_text(segment+'\n.globl _binary_data_phone_html_start\n_binary_data_phone_html_start:\n.incbin "'+
                             str(ROOT/'controller/data/phone.html')+'"\n.globl _binary_data_phone_html_end\n_binary_data_phone_html_end:\n')
    exe=tmp/'phone'
    subprocess.run(['c++','-std=c++17','-DTERRAIN_HTTP_FIXTURE','-O2',*[f'-I{p}' for p in [tmp,fixtures,inc,sdk]],
                    str(fixtures/'phone_http.cpp'),str(ROOT/'controller/src/RadioNet.cpp'),str(sdk/'SCS.cpp'),str(tmp/'page.S'),'-o',str(exe)],check=True)
    return exe

def main():
    with tempfile.TemporaryDirectory() as tmpdir,sync_playwright() as pw:
        tmp=Path(tmpdir)
        with subprocess.Popen([build(tmp)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as firmware:
            assert firmware.stdout.readline().strip()=='READY'
            lock=threading.Lock()
            def rpc(method,path,header='-',body=b'',host='192.168.4.1'):
                with lock:
                    firmware.stdin.write(f'{method} {path} {host} {header} {body.hex()}\n');firmware.stdin.flush()
                    line=firmware.stdout.readline().split()
                    return int(line[0]),bytes.fromhex(line[1]) if len(line)>1 else b''
            outage={'all':0.,'trace':0.}
            class Handler(BaseHTTPRequestHandler):
                def serve(self):
                    payload=self.rfile.read(int(self.headers.get('Content-Length','0')))
                    if time.monotonic()<outage['all'] or self.path.startswith('/trace?') and time.monotonic()<outage['trace']:
                        status,body=503,b''
                    else:status,body=rpc(self.command,self.path,self.headers.get('X-Terrain-Panel','-'),payload)
                    self.send_response(status)
                    self.send_header('Content-Type','text/html; charset=utf-8' if self.path=='/' else 'application/json' if self.path=='/state' else 'application/octet-stream')
                    self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
                do_GET=do_POST=serve
                def log_message(self,*args):pass
            server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
            worker=threading.Thread(target=server.serve_forever,daemon=True);worker.start()
            try:
                assert rpc('GET','/')[1]==(ROOT/'controller/data/phone.html').read_bytes()
                assert rpc('GET','/state',host='foreign.test')[0]==403 and rpc('POST','/command')[0]==403
                assert rpc('POST','/command','1',b'bad')[0]==400
                bins=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
                browser=pw.chromium.launch(executable_path=bins[-1] if bins else None,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
                p=browser.new_page(viewport={'width':390,'height':820},has_touch=True,is_mobile=True);p.set_default_timeout(16000)
                touch=p.context.new_cdp_session(p)
                def finger(button,pressed):
                    box=button.bounding_box()
                    points=[{'x':box['x']+box['width']/2,'y':box['y']+box['height']/2}] if pressed else []
                    touch.send('Input.dispatchTouchEvent',{'type':'touchStart' if pressed else 'touchEnd','touchPoints':points})
                url=f'http://127.0.0.1:{server.server_port}';p.goto(url)
                p.select_option('#gait','2');p.click('#arm');p.wait_for_selector('#stand:enabled')
                b=p.locator('[data-action="4"]')
                finger(b,True)
                p.wait_for_function("document.querySelector('#mode').textContent==='Вперёд'")
                p.wait_for_timeout(450);finger(b,False)
                p.wait_for_function("document.querySelector('#mode').textContent==='Стойка'")
                p.click('#off')
                p.wait_for_function("document.querySelector('#traceInfo').textContent.includes('запись остановлена')")
                p.wait_for_function(r"""()=>{const m=document.querySelector('#traceInfo').textContent.match(/Получено (\d+) из (\d+)/);return m&&+m[1]>10&&m[1]===m[2]}""")
                with p.expect_download() as dl:p.click('#saveTrace')
                path=tmp/'wire.json';dl.value.save_as(path);r=json.loads(path.read_bytes())
                assert not r['warnings'] and not r['capture']['open'] and r['capture']['end']=='phone operator'
                assert r['capture']['edge'] and r['count']==r['capture']['count']
                assert p.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
                lab=browser.new_page(offline=True);lab.goto((ROOT/'Terrain_Lab.html').as_uri())
                lab.wait_for_selector('#play:enabled');lab.locator('#file').set_input_files(str(path))
                lab.wait_for_function("document.querySelector('#message').textContent.includes('Расхождений состояний 0')")
                msg=lab.locator('#message').inner_text()
                assert float(re.search(r'разница целей ([\d,]+)',msg)[1].replace(',','.'))<.01,msg
                assert 'phone operator' in lab.locator('#hardware').inner_text()
                def neutral():
                    with lock:
                        firmware.stdin.write('NEUTRAL\n');firmware.stdin.flush()
                        assert firmware.stdout.readline().strip()=='200'
                def state():return json.loads(rpc('GET','/state')[1])
                def save(name):
                    with p.expect_download() as dl:p.click('#saveTrace')
                    dst=tmp/name;dl.value.save_as(dst);return json.loads(dst.read_bytes())
                radio_results={}
                for action,field in [('12','autoGait'),('13','traverse'),('14','bankStride')]:
                    neutral();p.select_option('#gait',action);p.click('#arm');p.wait_for_selector('#stand:enabled')
                    finger(b,True);p.wait_for_function("document.querySelector('#decision').textContent.includes('по одной лапе')")
                    p.wait_for_timeout(400);finger(b,False);p.click('#off')
                    p.wait_for_function(r"""()=>{const m=document.querySelector('#traceInfo').textContent.match(/Получено (\d+) из (\d+)/);return m&&+m[1]>10&&m[1]===m[2]&&document.querySelector('#traceInfo').textContent.includes('запись остановлена')}""")
                    capture=save('automatic.json')
                    assert capture['capture'][field]==1 and not capture['capture']['edge'] and not capture['capture']['crawl']
                    lab.locator('#file').set_input_files([]);lab.locator('#file').set_input_files(str(tmp/'automatic.json'))
                    lab.wait_for_function("document.querySelector('#autoDecision').hidden===false&&document.querySelector('#message').textContent.includes('Расхождений состояний 0')")
                    if field in ('traverse','bankStride'):lab.wait_for_function("document.querySelector('#autoPlane').textContent.includes('смещение по оптике')")
                    auto_error=float(re.search(r'разница целей ([\d,]+)',lab.locator('#message').inner_text())[1].replace(',','.'))
                    assert auto_error<.01
                    radio_results[field]=(capture['count'],auto_error)
                neutral();p.select_option('#gait','11');p.click('#arm');p.wait_for_selector('#stand:enabled')
                finger(b,True)
                p.wait_for_function("document.querySelector('#mode').textContent==='Вперёд'")
                outage['all']=time.monotonic()+1.75
                p.wait_for_timeout(530)
                faded=state();assert faded['mode']==2 and faded['direction']==3 and faded['release']
                p.wait_for_timeout(800)
                assert state()['mode']==0
                finger(b,False)
                p.wait_for_function(r"""()=>{const i=document.querySelector('#traceInfo').textContent,m=i.match(/Получено (\d+) из (\d+)/);return m&&+m[1]>40&&m[1]===m[2]&&i.includes('запись остановлена')&&document.querySelector('#notice').textContent.includes('radio heartbeat')}""")
                loss=save('loss.json');assert not loss['warnings'] and loss['capture']['end']=='radio heartbeat' and loss['count']==loss['capture']['count']
                assert loss['capture']['crawl']==1 and loss['capture']['edge']==0
                lab.locator('#file').set_input_files(str(tmp/'loss.json'))
                lab.wait_for_function("document.querySelector('#crawlFootfall').hidden===false&&document.querySelector('#message').textContent.includes('Расхождений состояний 0')")
                crawl_error=float(re.search(r'разница целей ([\d,]+)',lab.locator('#message').inner_text())[1].replace(',','.'))
                assert crawl_error<.01
                assert all(x=='—' for x in lab.locator('#crawlFeet tr td:last-child').all_text_contents())
                neutral();p.click('#arm');p.wait_for_selector('#stand:enabled')
                p.wait_for_function(r"()=>/Получено [1-9]\d* из/.test(document.querySelector('#traceInfo').textContent)&&document.querySelector('#traceInfo').textContent.includes('идёт запись')")
                outage['trace']=time.monotonic()+3.2
                p.wait_for_function("document.querySelector('#traceInfo').textContent.includes('разрыв передачи')")
                p.click('#off');p.wait_for_selector('#arm:enabled')
                gap=save('prefix.json');assert gap['warnings'] and 0<gap['count']<gap['capture']['first']
                summary=dict(physical_trials=0,normal_frames=r['count'],auto_frames=radio_results['autoGait'][0],auto_max_angle_error_deg=radio_results['autoGait'][1],
                    stride_frames=radio_results['bankStride'][0],stride_max_angle_error_deg=radio_results['bankStride'][1],
                    traverse_frames=radio_results['traverse'][0],traverse_max_angle_error_deg=radio_results['traverse'][1],crawl_max_angle_error_deg=crawl_error,loss_frames=loss['count'],loss_end=loss['capture']['end'],
                    partial_frames=gap['count'],partial_total=gap['capture']['count'],state_differences=0,
                    max_target_error_deg=float(re.search(r'разница целей ([\d,]+)',msg)[1].replace(',','.')))
                files=['checks/check_phone_http.py','checks/fixtures/phone_http.cpp','checks/fixtures/phone_sdk.h','controller/data/phone.html',
                       'controller/src/main.cpp','controller/src/RadioNet.cpp','controller/include/RadioTrace.h','lab/src/radio-trace.mjs']
                summary['sha256']={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files}
                (ROOT/'checks/radio_phone_run.json').write_text(json.dumps(summary,indent=2)+'\n')
                print({k:v for k,v in summary.items() if k!='sha256'})
                browser.close()
            finally:
                server.shutdown();server.server_close();worker.join();firmware.stdin.close()
if __name__=='__main__':main()
