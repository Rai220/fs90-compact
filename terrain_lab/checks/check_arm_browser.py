"""Verify real file loading, both release methods, seeded replay and old captures in offline Chromium."""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

def main():
    cases=json.loads((ROOT/'checks/arm_start.json').read_text())['cases']
    with sync_playwright() as pw:
        cached=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(headless=True,executable_path=cached[-1] if cached else None,
                                   args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=browser.new_page(offline=True,viewport={'width':1280,'height':820})
        errors=[];pg.on('pageerror',lambda e:errors.append(str(e)))
        pg.goto((ROOT/'Terrain_Lab.html').as_uri());pg.wait_for_selector('#play:enabled')
        ui=lambda key:pg.locator('#'+key)
        assert ui('armStart').input_value()=='checked' and ui('armInfo').is_visible()
        pg.locator('#packGrams').evaluate("e=>{e.value='';e.dispatchEvent(new Event('change'))}")  # Archived dynamics.
        ui('armStart').select_option('checked')
        for release,kind in [('gentle','checked'),('sudden','first')]:
            ui('armStart').select_option(kind);ui('armRelease').select_option(release);ui('trial').click()
            row=next(c for c in cases if c['config']['mode']=='home' and c['config']['seed']==42 and 'footGrip' not in c['config'] and
                     c['config']['armSupport']=='feet' and c['config']['armRelease']==release)[kind]
            assert str(row['forward_mm'])+' мм'==ui('dist').inner_text().replace('−','-').replace('-0 мм','0 мм')
            assert 'нагрузка четырёх стоп' in ui('armInfo').inner_text()
            with pg.expect_download() as download:ui('save').click()
            payload=Path(download.value.path()).read_bytes();record=json.loads(payload)
            assert ('armPose' in record['config'])==(kind=='checked') and record['config']['armRelease']==release
            assert len(record['frames'])==row['frames']
            ui('armStart').select_option('');ui('file').set_input_files(dict(name='trace.json',mimeType='application/json',buffer=payload))
            pg.wait_for_selector('#back:visible')
            assert 'Расхождений состояний 0' in ui('message').inner_text() and '0,0000°' in ui('message').inner_text()
            assert ui('armInfo').is_visible();ui('back').click()
        # Reproduce the one incomplete yard validation route using only the public controls.
        pg.locator('#packGrams').evaluate("e=>{e.value='';e.dispatchEvent(new Event('change'))}")  # Archived dynamics.
        ui('armStart').select_option('checked');ui('armRelease').select_option('gentle')
        ui('mode').select_option('yard');ui('variation').select_option('varied')
        for field,value in [('level','18'),('seed','52237')]:
            ui(field).fill(value);ui(field).press('Enter')
        pg.get_by_text('Масса, питание и дальномеры',exact=True).click()
        ui('voltage').select_option('11.1')
        for hz,mm,passed in [('0',625,False),('0.75',2038,True)]:
            ui('hz').select_option(hz);ui('trial').click()
            assert ui('dist').inner_text()==f'{mm} мм',ui('dist').inner_text()
            status=ui('message').inner_text()
            assert ('Маршрут пройден.' in status)==passed,status
            if not passed:
                assert 'ошибке сустава' in status and '10,13 с' in status,status
        ui('mode').select_option('flat');ui('hz').select_option('0')
        ui('seed').fill('42');ui('seed').press('Enter');ui('voltage').select_option('10.5')
        ui('fault').select_option('restrained');ui('trial').click()
        assert 'Прогресс потерян' in ui('brain').inner_text()
        with pg.expect_download() as download:ui('save').click()
        record=json.loads(Path(download.value.path()).read_text())
        assert [(f['time'],f['out']['state']) for i,f in enumerate(record['frames'])
                if not i or record['frames'][i-1]['out']['state']!=f['out']['state']]==[(0,1),(2.02,2),(5.44,3)]
        ui('file').set_input_files(str(ROOT/'checks/arm_example.json'));pg.wait_for_selector('#back:visible')
        assert 'Ориентация ESP32' in ui('armInfo').inner_text() and '12,0°' in ui('armInfo').inner_text()
        assert 'теста прошивки на компьютере' in ui('hardware').inner_text()
        assert 'Расхождений состояний 0' in ui('message').inner_text()
        with pg.expect_download() as download:ui('save').click()
        saved=json.loads(Path(download.value.path()).read_text())
        original=json.loads((ROOT/'checks/arm_example.json').read_text())
        assert saved['config']['armPose']==original['config']['armPose']
        assert saved['source']=='hardware' and saved['capture_warnings']==original['capture_warnings']
        ui('back').click();ui('armStart').select_option('checked');ui('adaptive').select_option('before')
        assert ui('armStart').is_disabled() and not ui('armInfo').is_visible()
        ui('adaptive').select_option('bank-stop');ui('armStart').select_option('checked')
        pg.set_viewport_size({'width':390,'height':800})
        assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        browser.close()
    print('Offline release, simulated and host USB data, original gait compatibility and mobile layout passed.')

if __name__=='__main__':main()
