"""Exercise the offline example and timeline against the solver and native ESP32-loop records."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]
def main():
    with sync_playwright() as pw, TemporaryDirectory() as tmp:
        bins=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(executable_path=bins[-1] if bins else None,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        p=browser.new_page(offline=True,viewport={'width':1280,'height':820})
        p.set_default_timeout(45000)
        errors=[];p.on('pageerror',lambda e:errors.append(str(e)))
        p.goto((ROOT/'Terrain_Lab.html').as_uri());p.locator('#play:enabled').wait_for()
        el=lambda k:p.locator('#'+k)
        study=json.loads((ROOT/'checks/auto_gait.json').read_text())['rows']
        demo=next(r['runs']['auto'] for r in study if r['series']=='development' and r['config']['mode']=='crossing' and r['config']['height']==12)
        el('autoBank').click();el('autoDecision').wait_for()
        assert el('mode').input_value()=='crossing' and el('trial').inner_text()=='Заезд 80 с'
        assert 'Маршрут пройден' in el('message').inner_text() and str(demo['forward_mm']) in el('message').inner_text()
        def verify_switches(expected):
            btns=el('autoSwitches').locator('button');assert btns.count()==len(expected)
            for i,(frame,mode) in enumerate(expected):
                btns.nth(i).click();assert int(el('timeline').input_value())==frame
                assert ('Диагональный' in el('autoSelected').inner_text())==bool(mode)
        verify_switches([(round(e['time_s']*50),e['mode']) for e in demo['switches']])
        with p.expect_download() as dl:el('save').click()
        path=Path(tmp)/'crossing.json';dl.value.save_as(path)
        el('file').set_input_files(str(path));p.wait_for_function("document.querySelector('#message').textContent.includes('Расхождений состояний 0')")
        assert len(json.loads(path.read_bytes())['frames'])==4000
        el('file').set_input_files(str(ROOT/'checks/auto_example.json'))
        p.wait_for_function("document.querySelector('#hardware').textContent.includes('программными')")
        native=json.loads((ROOT/'checks/control_cycle.json').read_text())['cases']['auto_gait']['switch_frames']
        verify_switches([(j,i%2) for i,j in enumerate(native)])
        el('back').click();el('mode').select_option('crossing');el('level').fill('-12');el('level').dispatch_event('change')
        el('phonePanel').locator('summary').click()
        frame=p.frame_locator('#phoneSlot iframe');frame.locator('#gait').select_option('12');frame.locator('#arm').click()
        frame.locator('#stand:enabled').wait_for();assert el('adaptive').input_value()=='auto-gait'
        frame.locator('#off').click();frame.locator('#arm:enabled').wait_for()
        p.set_viewport_size({'width':390,'height':820});assert p.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        browser.close();print('Offline route, three gait choices, native trace, radio and mobile layout passed.')
if __name__=='__main__':main()
