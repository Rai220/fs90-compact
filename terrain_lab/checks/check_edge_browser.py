"""Check both offline demos and reconstruct the selected trajectory from an ESP32 host trace."""
import json
import re
from pathlib import Path
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]


def main():
    study=json.loads((ROOT/'checks/edge_swing.json').read_text())
    firmware=json.loads((ROOT/'checks/control_cycle.json').read_text())['cases']['edge_gait']
    known={r['config']['seed']:r['runs']['auto'] for r in study['rows'] if r['series']=='development'}
    with sync_playwright() as pw, TemporaryDirectory() as tmp:
        bins=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(executable_path=bins[-1] if bins else None,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        page=browser.new_page(offline=True,viewport={'width':1280,'height':820})
        page.set_default_timeout(45000)
        errors=[];page.on('pageerror',lambda err:errors.append(str(err)))
        el=lambda key:page.locator('#'+key)
        def seek(i):
            el('timeline').fill(str(i));el('timeline').dispatch_event('input')
        def delayed():
            return 'с задержкой' in el('edgeDecision').inner_text()
        def verify_replay():
            page.wait_for_function("document.querySelector('#message').textContent.includes('Расхождений состояний 0')")
            difference=re.search(r'разница целей ([\d,]+)',el('message').inner_text())
            assert difference and float(difference[1].replace(',','.'))<.01
        page.goto((ROOT/'Terrain_Lab.html').as_uri())
        page.wait_for_selector('#play:enabled')
        for key,seed in [('edgeSill',82021),('edgeYard',52237)]:
            el(key).click()
            result=known[seed];expect=bool(result['active_frames'])
            assert 'Маршрут пройден.' in el('message').inner_text() and str(result['forward_mm'])+' мм' in el('message').inner_text()
            assert el('adaptive').input_value()=='edge' and delayed()==expect
            if expect:assert el('timeline').input_value()==str(round(result['switches'][0]['time_s']*50))
            with page.expect_download() as dl:el('save').click()
            path=Path(tmp)/'trace.json';dl.value.save_as(path)
            rec=json.loads(path.read_bytes())
            assert rec['config']['revision']=='edge-swing-v1' and len(rec['frames'])==result['frames']
            el('file').set_input_files(str(path))
            verify_replay()
            seek(0);assert not delayed()
            for change in result['switches']:
                i=round(change['time_s']*50);seek(i-1);assert delayed()!=change['delayed']
                seek(i);assert delayed()==change['delayed']
        el('file').set_input_files(str(ROOT/'checks/edge_example.json'))
        verify_replay()
        first,last=firmware['delayed_frames_inclusive']
        for i,expected in [(first-1,False),(first,True),(last,True),(last+1,False)]:
            seek(i);assert delayed()==expected
        assert 'заданы программно' in el('hardware').inner_text()
        el('back').click();el('reset').click();el('step').click()
        assert el('edgeDecision').is_visible() and 'пересчитано' not in el('edgeDecision').inner_text()
        page.set_viewport_size({'width':390,'height':820})
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1') and not errors,errors
        browser.close()
    print('Both demos, controller decisions, single-step, saved simulations and firmware trace passed offline.')


if __name__=='__main__':main()
