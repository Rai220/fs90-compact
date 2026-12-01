"""Check both observed outcomes, arbitrary course comparison and lossless replay in the offline UI."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

def main():
    with sync_playwright() as pw,TemporaryDirectory() as tmp:
        shells=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        b=pw.chromium.launch(executable_path=shells[-1] if shells else None,
            args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=b.new_page(offline=True,viewport={'width':1240,'height':820})
        pg.set_default_timeout(75000)
        errors=[];pg.on('pageerror',lambda e:errors.append(str(e)))
        el=lambda k:pg.locator('#'+k)
        pg.goto((ROOT/'Terrain_Lab.html').as_uri());pg.locator('#play:enabled').wait_for()
        el('descentLab').locator('summary').click()
        for button,reason,joint,t in [('descentDemo','пройден','5','40,05'),('descentLoss','потерян','2','44,55')]:
            el(button).click()
            pg.wait_for_function('(s)=>descentStatus.textContent.includes(s)',arg=reason)
            assert t in el('descentStatus').inner_text() and el('joint').input_value()==joint
            assert el('bankCompare').is_visible() and el('descentSupport').is_visible()
            assert 'нормальных сил' in el('descentSupport').inner_text()
            at=el('timeline').input_value()
            el('bankOld').click();assert el('timeline').input_value()==at and 'перенос опоры вперёд' not in el('autoPlane').inner_text()
            el('bankNew').click();assert el('timeline').input_value()==at and 'перенос опоры вперёд' in el('autoPlane').inner_text()
            el('descentFirst').click()
            assert 0<int(el('timeline').input_value())<int(at) and '0,0 мм' not in el('autoPlane').inner_text().split('перенос опоры вперёд')[-1]
        with pg.expect_download() as d:el('save').click()
        dest=Path(tmp)/'run.json';d.value.save_as(dest)
        record=json.loads(dest.read_bytes())
        assert record['source']=='simulation' and record['config']['revision']=='descent-v1'
        el('file').set_input_files(str(dest));pg.wait_for_selector('#bankCompare',state='hidden')
        assert 'Расхождений состояний 0' in el('message').inner_text()
        assert '0,0000°' in el('message').inner_text()
        el('back').click();el('mode').select_option('flat');el('descentCurrent').click()
        assert 'Выберите маршрут' in el('descentStatus').inner_text()
        el('mode').select_option('home');el('seed').fill('700001');el('descentCurrent').click()
        pg.wait_for_function("descentStatus.textContent.includes('Исход')||descentStatus.textContent.includes('С переносом')")
        assert el('bankCompare').is_visible() and el('seed').input_value()=='700001'
        pg.set_viewport_size({'width':390,'height':820});assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        b.close()
    files=['Terrain_Lab.html','lab/src/app.mjs','lab/src/page.html','checks/check_descent_browser.py']
    result=dict(physical_tests=0,demonstrations=2,arbitrary_home=True,
             hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in files})
    (ROOT/'checks/descent_browser.json').write_text(json.dumps(result,indent=2)+'\n')
    print('Two opposed outcomes, shared time, first shift, fresh home course, export/import and mobile passed.')


if __name__=='__main__':main()
