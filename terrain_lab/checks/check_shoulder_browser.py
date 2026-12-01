"""Open the distributed file offline, compare both shoulder sets, export, reopen and replay the failure."""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

def main():
    cases=json.loads((ROOT/'checks/shoulder_routes.json').read_text())['cases']
    def case(mode,seed):
        return next(c for c in cases if c['config']['mode']==mode and c['config']['seed']==seed)
    def number(data):
        return float(data.replace(',','.').replace('\xa0',''))
    with sync_playwright() as pw:
        cached=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(headless=True,executable_path=cached[-1] if cached else None,
            args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=browser.new_page(offline=True,viewport={'width':1280,'height':850})
        errors=[];pg.on('pageerror',lambda err:errors.append(str(err)))
        pg.goto((ROOT/'Terrain_Lab.html').as_uri())
        pg.wait_for_selector('#compareShoulders:enabled')
        ui=lambda name:pg.locator('#'+name)
        assert ui('shoulder').input_value()=='printed' and ui('shownM').inner_text()=='1,35'
        pg.locator('aside summary').click()
        def compare(mode,seed,equal=False):
            expected=case(mode,seed)['runs']
            ui('compareShoulders').click();pg.wait_for_selector('#shoulderPair:visible')
            rows=pg.locator('#shoulderRows tr');assert rows.count()==2
            for i,kind in enumerate(['printed','metal']):
                record=expected['metal_equal_mass' if equal and kind=='metal' else kind]
                cells=rows.nth(i).locator('td')
                assert abs(number(cells.nth(1).inner_text())-(1.349 if equal or kind=='printed' else 1.33))<.0005
                assert int(cells.nth(2).inner_text())==record['forward_mm']
                assert int(cells.nth(3).inner_text())==record['max_lateral_mm']
                assert (cells.nth(4).inner_text()=='Пройден')==record['passed']
                cells.first.locator('button').click()
                assert ('печатные' if kind=='printed' else 'заводские') in ui('shownShoulder').inner_text()
                assert 'Расхождений состояний 0' in ui('message').inner_text()
            return rows
        ui('printedSill').click()
        rows=compare('home',101)
        rows.first.locator('button').click()
        with pg.expect_download() as download:ui('save').click()
        file=Path(download.value.path());trace=json.loads(file.read_text())
        assert trace['config']['shoulder']=='printed' and len(trace['frames'])==1800
        assert abs(trace['config']['mass']-1.3490778524)<1e-6
        ui('back').click();ui('shoulder').select_option('metal')
        ui('file').set_input_files(dict(name='printed.json',mimeType='application/json',buffer=file.read_bytes()))
        pg.wait_for_function("shownShoulder.textContent==='печатные плечи'")
        assert ui('shownM').inner_text()=='1,35' and not ui('shoulderPair').is_visible()
        ui('back').click();assert 'заводские' in ui('shownShoulder').inner_text()
        ui('printedRocks').click()
        rows=compare('yard',31121)
        rows.first.locator('button').click()
        with pg.expect_download() as download:ui('save').click()
        trace=json.loads(Path(download.value.path()).read_text())
        assert trace['config']['seed']==31121 and trace['frames'][-1]['cutout']['joint']==5
        ui('back').click();ui('mass').select_option('printed-mass')
        compare('yard',31121,True)
        pg.set_viewport_size({'width':390,'height':820})
        assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        browser.close()
    print('Offline printed and factory routes, nominal and equal mass, export/import, tracking cutoff and mobile layout passed.')

if __name__=='__main__':main()
