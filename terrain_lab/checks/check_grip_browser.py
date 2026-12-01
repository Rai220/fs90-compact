"""Exercise force entry, route comparison and offline export/import in the distributed polygon."""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]

def main():
    report = json.loads((ROOT/'checks/foot_grip.json').read_text())
    expected = next(c['runs'] for c in report['cases'] if c['config']['mode']=='home' and c['config']['seed']==42)
    with sync_playwright() as pw:
        cached = sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser = pw.chromium.launch(headless=True, executable_path=cached[-1] if cached else None,
                                     args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg = browser.new_page(offline=True, viewport={'width':1280,'height':840})
        errors=[]; pg.on('pageerror', lambda e: errors.append(str(e)))
        pg.goto((ROOT/'Terrain_Lab.html').as_uri()); pg.wait_for_selector('#play:enabled')
        ui = lambda id: pg.locator('#'+id)
        pg.locator('#packGrams').evaluate("e=>{e.value='';e.dispatchEvent(new Event('change'))}")  # Archived dynamics.
        ui('armStart').select_option('')  # Reproduce the original ground-settled grip trials.
        pg.locator('#gripPanel > summary').click(); ui('gripApply').click()
        assert ui('gripError').inner_text() and not ui('gripTable').is_visible()
        ui('gripExample').click()
        assert '(демо)' in ui('gripActive').inner_text() and '0,2' in ui('gripRows').inner_text()
        ui('trial').click(); message=ui('message').inner_text()
        for text in ['Старт походки отклонён',str(expected['measured']['forward_mm'])+' мм',
                     'том же порядке контактов '+str(expected['matched']['forward_mm']),
                     'Исходная сцена · '+str(expected['stock']['forward_mm'])]:
            assert text in message, message
        with pg.expect_download() as download: ui('save').click()
        trace=Path(download.value.path()).read_bytes()
        record=json.loads(trace); assert record['config']['footGrip']['samples'][0]['source']=='example' and len(record['frames'])==1
        ui('gripCone').select_option('elliptic'); ui('trial').click()
        msg=ui('message').inner_text()
        assert 'Круговая' in ui('gripActive').inner_text()
        assert 'том же порядке контактов '+str(expected['matched_elliptic']['forward_mm']) in msg
        assert 'с заданным коэффициентом '+str(expected['measured_elliptic']['forward_mm']) in msg
        ui('gripMaterial').select_option('rug'); ui('gripNormal').fill('400'); ui('gripForce').fill('151,5 150 152')
        ui('gripNote').fill('Мой ковёр'); ui('gripApply').click()
        assert ui('gripRows').locator('tr').count()==2 and 'Мой ковёр' in ui('gripRows').inner_text()
        with pg.expect_download() as download: ui('gripSave').click()
        series=Path(download.value.path()).read_bytes()
        profile=json.loads(series); assert profile['cone']=='elliptic' and profile['samples'][1]['pull_gf']==[151.5,150,152]
        pg.get_by_role('button',name='Убрать · Ковёр').click()
        assert ui('gripRows').locator('tr').count()==1
        pg.get_by_role('button',name='Убрать · Плитка и основной пол').click()
        assert not ui('gripTable').is_visible()
        def upload(el,name,data):
            ui(el).set_input_files(dict(name=name,mimeType='application/json',buffer=data))
        ui('gripCone').select_option('pyramidal'); upload('gripFile','series.json',series); pg.wait_for_selector('#gripRows tr:nth-child(2)')
        assert ui('gripCone').input_value()=='elliptic'
        upload('gripFile','bad.json',b'{}'); pg.wait_for_function("gripError.textContent.length>0")
        assert ui('gripRows').locator('tr').count()==2
        ui('mode').select_option('yard'); assert 'отсутствуют' in ui('gripActive').inner_text()
        upload('file','trace.json',trace); pg.wait_for_function("status.textContent==='Просмотр записи' || document.querySelector('#back').hidden===false")
        assert '(демо)' in ui('gripActive').inner_text() and 'Круговая' not in ui('gripActive').inner_text() and 'Расхождений состояний 0' in ui('message').inner_text()
        ui('back').click(); assert 'отсутствуют' in ui('gripActive').inner_text()
        pg.locator('aside summary').click(); ui('printedSill').click()
        assert not ui('gripTable').is_visible() and not ui('gripActive').inner_text()
        pg.set_viewport_size({'width':390,'height':840})
        ui('gripExample').click()
        assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors, errors
        browser.close()
    print('Offline material entry, paired control, trace replay, profile roundtrip and mobile layout passed.')

if __name__=='__main__':
    main()
