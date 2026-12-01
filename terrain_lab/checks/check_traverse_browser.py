"""Exercise the offline crossing comparison, raw ESP32 replay, and phone control."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]

def main():
    with sync_playwright() as pw, TemporaryDirectory() as tmp:
        bins = sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser = pw.chromium.launch(executable_path=bins[-1] if bins else None,
            args=['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
        p = browser.new_page(offline=True, viewport={'width':1280,'height':820})
        p.set_default_timeout(60000)
        errors = []
        p.on('pageerror', lambda e: errors.append(str(e)))
        p.goto((ROOT/'Terrain_Lab.html').as_uri())
        el = lambda key: p.locator('#'+key)
        p.locator('#play:enabled').wait_for()
        el('bankCourse').click()
        el('bankCompare').wait_for()
        results=el('bankResult').inner_text()
        assert '344 мм' in results and '143 мм' in results and 'маршрут пройден' in results,results
        assert el('level').input_value()=='15' and 'снижение корпуса' in el('autoPlane').inner_text()
        at=int(el('timeline').input_value());assert 1400<at<1450
        el('bankOld').click()
        assert 'снижение корпуса' not in el('autoPlane').inner_text() and int(el('timeline').input_value())==at
        assert int(el('timeline').get_attribute('max'))==at
        el('bankNew').click()
        assert int(el('timeline').get_attribute('max'))==3999 and int(el('timeline').input_value())==at
        assert 'снижение корпуса' in el('autoPlane').inner_text()
        colors=el('track').evaluate("""c=>{const a=c.getContext('2d').getImageData(0,0,c.width,c.height).data;
           const n=[0,0];for(let i=0;i<a.length;i+=4){if(a[i]===166&&a[i+1]===96&&a[i+2]===50)n[0]++;
           if(a[i]===34&&a[i+1]===86&&a[i+2]===64)n[1]++;}return n;}""")
        assert min(colors)>15,colors
        with p.expect_download() as download: el('save').click()
        path=Path(tmp)/'test.json';download.value.save_as(path)
        assert json.loads(path.read_bytes())['config']['revision']=='traverse-v1'
        el('file').set_input_files(str(path));el('bankCompare').wait_for(state='hidden')
        assert 'Расхождений состояний 0' in el('message').inner_text()
        el('file').set_input_files(str(ROOT/'checks/traverse_example.json'))
        p.wait_for_function("document.querySelector('#hardware').textContent.includes('программными')")
        assert not el('trackWrap').is_visible() and 'смещение по оптике' in el('autoPlane').inner_text()
        el('back').click();el('phonePanel').locator('summary').click()
        phone=p.frame_locator('#phoneSlot iframe')
        phone.locator('#gait').select_option('13');phone.locator('#arm').click()
        phone.locator('#stand:enabled').wait_for()
        assert el('adaptive').input_value()=='traverse'
        phone.locator('#off').click();phone.locator('#arm:enabled').wait_for()
        p.set_viewport_size({'width':390,'height':820})
        assert p.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        browser.close()
        print('Paired +15 degree route, both plotted paths, USB and simulation replays, phone and small screen passed.')

if __name__=='__main__':
    main()
