"""Exercise the public controls, compare both robots, then replay simulated and firmware I/O traces."""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

def main():
    with sync_playwright() as pw:
        cached=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(headless=True,executable_path=cached[-1] if cached else None,
                                   args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=browser.new_page(offline=True,viewport={'width':1240,'height':820})
        problems=[];pg.on('pageerror',lambda e:problems.append(str(e)))
        ui=lambda key:pg.locator('#'+key)
        pg.goto((ROOT/'Terrain_Lab.html').as_uri());pg.wait_for_selector('#play:enabled')
        pg.get_by_text('Масса, питание и дальномеры',exact=True).click();ui('kneeCase').click()
        assert ui('kneeCadence').input_value()=='knee'
        ui('trial').click()
        msg=ui('message').inner_text()
        assert 'Темп по коленям · 2340 мм' in msg and 'Только по уклону · 625 мм' in msg,msg
        with pg.expect_download() as dl:ui('save').click()
        capture=json.loads(Path(dl.value.path()).read_text())
        first=next(i for i,f in enumerate(capture['frames']) if f['kneeCadence']['legs'])
        assert capture['frames'][first]['kneeCadence']['legs']==1 and first==126
        def upload(record):
            ui('file').set_input_files(dict(name='test.json',mimeType='application/json',buffer=json.dumps(record).encode()))
            pg.wait_for_function("document.querySelector('#message').textContent.includes('Расхождений темпа')")
            return ui('message').inner_text()
        assert 'Расхождений темпа и сработавших коленей 0.' in upload(capture)
        assert ui('kneeMark').locator('option').count()>=3
        ui('kneeMark').select_option(str(first));assert ui('timeline').input_value()==str(first)
        assert 'Отставание колена: Передняя левая' in ui('sensor').inner_text()
        ui('back').click()
        capture['frames'][first]['kneeCadence']['legs']=2
        assert 'Расхождений темпа и сработавших коленей 1.' in upload(capture)
        ui('back').click()
        hardware=json.loads((ROOT/'checks/knee_example.json').read_text())
        status=upload(hardware)
        assert 'Расхождений состояний 0.' in status and 'Расхождений темпа и сработавших коленей 0.' in status,status
        assert 'программно' in ui('hardware').inner_text()
        ui('back').click()
        ui('kneeCase').click()
        for field,value in [('level','22'),('seed','67111')]:
            ui(field).fill(value);ui(field).press('Enter')
        ui('mass').select_option('payload60');ui('voltage').select_option('10.5');ui('trial').click()
        status=ui('message').inner_text()
        assert 'Темп по коленям · 514 мм' in status and 'Только по уклону · 2230 мм' in status,status
        pg.set_viewport_size({'width':390,'height':800})
        assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1') and not problems,problems
        browser.close()
    print('Offline route comparison, affected knee, independent cadence replay, USB fixture and narrow layout passed.')

if __name__=='__main__':main()
