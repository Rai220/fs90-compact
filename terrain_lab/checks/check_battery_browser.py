"""Run and reopen two weighed packs on the same 18 mm sill in the shipped offline page."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]


def main():
    study=json.loads((ROOT/'checks/battery_routes.json').read_bytes())
    route=next(r for r in study['rows'] if r['config']['mode']=='home' and r['config']['seed']==82021)
    with sync_playwright() as pw, TemporaryDirectory() as tmp:
        bins=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(executable_path=bins[-1] if bins else None,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        p=browser.new_page(offline=True,viewport={'width':1280,'height':820})
        p.set_default_timeout(60000)
        errors=[];p.on('pageerror',lambda e:errors.append(str(e)))
        el=lambda key:p.locator('#'+key)
        p.goto((ROOT/'Terrain_Lab.html').as_uri())
        p.wait_for_selector('#play:enabled')
        el('powerPanel').locator('summary').click()
        assert el('packGrams').input_value()=='80'
        el('packSill').click()
        assert el('packGrams').input_value()=='100' and el('joint').input_value()=='2'
        assert '1127 мм' in el('dist').inner_text() and '19,03 с' in el('message').inner_text()
        el('adaptive').select_option('clearance');el('trial').click()
        assert str(route['heavy_high_step']['distance_mm'])+' / 1127 мм' in el('message').inner_text()
        assert '22,02 с' in el('message').inner_text() and el('packGrams').input_value()=='100'
        el('adaptive').select_option('bank-stop')
        for grams in [60,80,100]:
            el('packGrams').fill(str(grams));el('packGrams').press('Tab')
            el('trial').click()
            outcome=route['runs'][str(grams)]
            assert ('Маршрут пройден.' in el('message').inner_text())==outcome['passed']
            assert str(outcome['distance_mm']) in el('dist').inner_text()
            with p.expect_download() as dl:el('save').click()
            path=Path(tmp)/f'{grams}.json';dl.value.save_as(path)
            record=json.loads(path.read_bytes())
            assert record['config']['packGrams']==grams and abs(record['config']['mass']-outcome['mass_kg'])<1e-9
        el('file').set_input_files(str(path))
        p.wait_for_function("document.querySelector('#message').textContent.includes('Расхождений состояний 0')")
        assert '100,0 г' in el('packRead').inner_text()
        el('timeline').fill(str(len(record['frames'])-1));el('timeline').dispatch_event('input')
        el('inspectContact').click()
        el('contactDetail').wait_for()
        invalid={**record,'config':{**record['config'],'packGrams':110}}
        el('file').set_input_files({'name':'bad.json','mimeType':'application/json','buffer':json.dumps(invalid).encode()})
        p.wait_for_function("document.querySelector('#message').textContent.includes('Некорректная масса батареи')")
        el('back').click()
        el('packGrams').fill('101')
        assert not el('packGrams').evaluate('e=>e.validity.valid')
        el('packGrams').fill('');el('packGrams').press('Tab')
        el('trial').click()
        assert str(route['runs']['reference']['distance_mm']) in el('dist').inner_text()
        p.set_viewport_size({'width':390,'height':820})
        assert p.evaluate('document.documentElement.scrollWidth<=innerWidth+1') and not errors,errors
        browser.close()
    print('Offline battery entry, nominal reference, pass/cutout, exact saved run, contact replay and mobile layout passed.')


if __name__=='__main__':main()
