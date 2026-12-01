"""Use the shipped offline file, compare both runs at the same yard station, then replay a native firmware trace."""
import json
import re
from pathlib import Path
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

def main():
    expected=next(r for r in json.loads((ROOT/'checks/crawl_routes.json').read_text())['rows'] if 'near_failure' in r)
    with sync_playwright() as pw, TemporaryDirectory() as temp:
        bins=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(executable_path=bins[-1] if bins else None,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        page=browser.new_page(offline=True,viewport={'width':1280,'height':850});page.set_default_timeout(45000)
        errors=[];page.on('pageerror',lambda exc:errors.append(str(exc)))
        page.goto((ROOT/'Terrain_Lab.html').as_uri());page.locator('#play:enabled').wait_for()
        el=lambda k:page.locator('#'+k)
        el('crawlYard').click();el('crawlPair').wait_for()
        for key in ['edge','crawl']:
            assert str(expected['runs'][key]['forward_mm'])+' мм' in el('crawlComparison').inner_text()
        assert el('crawlFootfall').is_visible() and el('crawlFeet').locator('tr').count()==4
        el('crawlSensors').locator('summary').click();el('crawlSignal').select_option('stopped')
        assert 'Прогресс потерян' in el('signalRead').inner_text()
        el('crawlSignal').select_option('blind');assert 'Прогресс потерян' not in el('signalRead').inner_text()
        el('crawlSignal').select_option('lag');assert 'Задержка сустава' in el('signalRead').inner_text()
        stations=[]
        for key,button,revision in [('crawl','watchCrawl','crawl-v1'),('edge','watchEdge','edge-swing-v1')]:
            el(button).click();index=int(el('timeline').input_value())
            assert 'Расхождений состояний 0' in el('message').inner_text()
            with page.expect_download() as event:el('save').click()
            path=Path(temp)/(key+'.json');event.value.save_as(path);record=json.loads(path.read_bytes())
            assert record['config']['revision']==revision and len(record['frames'])==expected['runs'][key]['frames']
            f=record['frames'][index];stations.append(f['qpos'][0])
            if key=='crawl':
                assert all(x.endswith(' Н') for x in el('crawlFeet').locator('tr td:last-child').all_text_contents())
                el('file').set_input_files(str(path));el('crawlFootfall').wait_for()
                assert 'Расхождений состояний 0' in el('message').inner_text()
            else:assert f['cutout']['joint']==5
        assert abs(stations[0]-stations[1])<.003,stations
        el('file').set_input_files(str(ROOT/'checks/crawl_example.json'))
        el('crawlFootfall').wait_for()
        assert float(re.search(r'разница целей ([\d,]+)',el('message').inner_text())[1].replace(',','.'))<.01
        assert el('crawlFeet').locator('tr td:last-child').all_text_contents()==['—']*4
        el('timeline').fill('80');el('timeline').dispatch_event('input')
        assert '0,00 Гц' not in el('crawlTempo').inner_text()
        page.set_viewport_size({'width':390,'height':820});assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        browser.close()
        print('Matched yard stations (m)',stations,'and native trace checked offline.')

if __name__=='__main__':main()
