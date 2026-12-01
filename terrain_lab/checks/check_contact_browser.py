"""Exercise the shipped offline page with physics traces, CAD contact profiles and an ESP32 trace."""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright
ROOT=Path(__file__).resolve().parents[1]

def main():
    with sync_playwright() as pw:
        binaries=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(headless=True,executable_path=binaries[-1] if binaries else None,
                                   args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=browser.new_page(offline=True,viewport={'width':1280,'height':820});pg.set_default_timeout(60000)
        problems=[];pg.on('pageerror',lambda e:problems.append(str(e)))
        el=lambda key:pg.locator('#'+key)
        pg.goto((ROOT/'Terrain_Lab.html').as_uri());pg.wait_for_selector('#play:enabled')
        el('contactExample').click();pg.wait_for_selector('#contactDetail:visible')
        assert el('joint').input_value()=='5' and el('timeline').input_value()=='506'
        assert '0,740' in el('contactSummary').inner_text() and '15,7°' in el('contactSummary').inner_text()
        assert el('contactTable').locator('tbody tr').count()==1
        row=el('contactTable').inner_text()
        assert all(v in row for v in ('грунт 9·3','7,47','-99,1','-0,740')),row
        pg.set_viewport_size({'width':390,'height':800});assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        pg.set_viewport_size({'width':1280,'height':820})
        el('timeline').fill('486');el('timeline').dispatch_event('input')
        assert 'Кадр 486' in el('contactStatus').inner_text()
        el('timeline').fill('480');el('timeline').dispatch_event('input')
        assert el('contactDetail').is_hidden()
        el('back').click()
        pg.get_by_text('Сцепление стоп с покрытием',exact=True).click()
        el('footCompare').click();pg.wait_for_selector('#footResults:visible')
        result=el('footResults').inner_text()
        assert all(text in result for text in ('625','2432','2511')),result
        el('footResults').get_by_role('button',name='Кольцо · сетка').click()
        with pg.expect_download() as dl:el('save').click()
        trace=json.loads(Path(dl.value.path()).read_text());assert trace['config']['footProfile']=='ring'
        el('file').set_input_files(dict(name='ring.json',mimeType='application/json',buffer=json.dumps(trace).encode()))
        pg.wait_for_function("document.querySelector('#timeline').value==='0'")
        el('timeline').fill('505');el('timeline').dispatch_event('input');el('inspectContact').click()
        pg.wait_for_selector('#contactDetail:visible')
        assert 'Кадр 505' in el('contactStatus').inner_text()
        el('back').click()
        trace['frames'][0]['effort'][0]+=.05
        el('file').set_input_files(dict(name='changed.json',mimeType='application/json',buffer=json.dumps(trace).encode()))
        pg.wait_for_selector('#back:visible');el('inspectContact').click()
        pg.wait_for_function("document.querySelector('#contactStatus').textContent.includes('разошлась')")
        assert el('contactDetail').is_hidden()
        el('file').set_input_files(str(ROOT/'checks/knee_example.json'))
        pg.wait_for_function("document.querySelector('#contactPanel').hidden")
        el('back').click();pg.set_viewport_size({'width':390,'height':800})
        wide=pg.evaluate("""[...document.querySelectorAll('body *')].filter(e=>e.getBoundingClientRect().right>innerWidth+1).slice(0,12).map(e=>[e.tagName,e.id,e.clientWidth,Math.round(e.getBoundingClientRect().right)])""")
        assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1') and not problems,(wide,problems)
        browser.close()
    print('Offline live inspection, contact window, three physical models, import, divergence and hardware boundaries passed.')
if __name__=='__main__':main()
