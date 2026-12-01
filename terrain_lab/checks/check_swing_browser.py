"""Compare both physical runs through the offline UI and replay a host run of the board firmware."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
from playwright.sync_api import sync_playwright
ROOT=Path(__file__).resolve().parents[1]
def main():
    with sync_playwright() as pw, TemporaryDirectory() as tmp:
        bins=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        b=pw.chromium.launch(executable_path=bins[-1] if bins else None,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        p=b.new_page(offline=True,viewport={'width':1280,'height':820})
        p.set_default_timeout(45000)
        errors=[];p.on('pageerror',lambda e:errors.append(str(e)))
        el=lambda key:p.locator('#'+key)
        p.goto((ROOT/'Terrain_Lab.html').as_uri());p.wait_for_selector('#play:enabled')
        assert el('adaptive').input_value()=='bank-stop'
        p.locator('details').filter(has=el('swingCase')).locator('summary').first.click()
        el('swingCase').click();el('swingPair').wait_for()
        msg=el('message').inner_text()
        assert 'Маршрут пройден.' in msg and '2272 / 1248 мм' in msg and '22,78' in msg,msg
        assert el('joint').input_value()=='2' and '21,92 с' in el('swingWindow').inner_text()
        records=[]
        for name,revision in [('swingOriginal','bank-stop-v1'),('swingModified','swing-clearance-v1')]:
            el(name).click()
            assert el('timeline').input_value()=='1096' and 'целей 0,0000°' in el('message').inner_text()
            with p.expect_download() as dl:el('save').click()
            path=Path(tmp)/(revision+'.json');dl.value.save_as(path)
            record=json.loads(path.read_text())
            assert record['config']['revision']==revision and record['config']['footProfile']=='ring'
            records.append(record)
        assert records[0]['frames'][-1]['cutout']['joint']==2 and len(records[1]['frames'])==1800
        el('timeline').fill('700');el('timeline').dispatch_event('input')
        el('joint').select_option('11')
        assert 'Правая задняя' in el('swingWindow').inner_text() and '14,00 с' in el('swingWindow').inner_text()
        el('swingOriginal').click()
        assert el('timeline').input_value()=='700'
        el('file').set_input_files(str(path));p.wait_for_function("document.querySelector('#timeline').value==='0'")
        assert el('swingPair').is_hidden() and 'целей 0,0000°' in el('message').inner_text()
        el('file').set_input_files(str(ROOT/'checks/swing_example.json'))
        p.wait_for_function("document.querySelector('#hardware').textContent.includes('прошивки')")
        msg=el('message').inner_text()
        assert 'Расхождений состояний 0.' in msg and float(msg.split('целей ')[1].split('°')[0].replace(',','.'))<.01,msg
        el('back').click();el('adaptive').select_option('clearance');el('mode').select_option('flat')
        el('armStart').select_option('');el('step').click()
        assert '0,02' in el('tm').inner_text()
        p.set_viewport_size({'width':390,'height':800})
        first=p.locator('details').filter(has=el('swingCase'))
        if not first.evaluate('(e)=>e.open'):first.locator('summary').first.click()
        el('swingCase').click();el('swingPair').wait_for()
        assert p.evaluate('document.documentElement.scrollWidth<=innerWidth+1') and not errors,errors
        b.close()
    print('Two matched offline replays, encoder trajectories, frame sync, firmware replay and mobile layout passed.')
if __name__=='__main__':main()
