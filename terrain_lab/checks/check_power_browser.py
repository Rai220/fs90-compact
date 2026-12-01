"""Exercise power comparisons, trace provenance, cutouts and CSV integration in the offline page."""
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
        page = browser.new_page(offline=True, viewport={'width': 1280, 'height': 820})
        page.set_default_timeout(60000)
        errors = []
        page.on('pageerror', lambda e: errors.append(str(e)))
        el = lambda key: page.locator('#'+key)

        def wait_text(key, text):
            page.wait_for_function('([k, s])=>document.getElementById(k).textContent.includes(s)', arg=[key, text])

        def save(name):
            with page.expect_download() as event:
                el('save').click()
            path = Path(tmp)/name
            event.value.save_as(path)
            return path, json.loads(path.read_text())

        def upload(key, name, body, mime):
            el(key).set_input_files({'name': name, 'mimeType': mime, 'buffer': body.encode()})

        page.goto((ROOT/'Terrain_Lab.html').as_uri())
        el('play').wait_for()
        page.wait_for_selector('#play:enabled')
        el('powerPanel').locator('summary').click()
        el('powerCompare').click()
        el('powerCases').wait_for()
        choices = el('powerCases').locator('button')
        assert choices.count() == 3
        for index, voltage in enumerate([10.5, 11.1, 11.7]):
            choices.nth(index).click()
            wait_text('powerRun', '2 мс')
            path, trace = save('run.json')
            assert trace['config']['voltage'] == voltage and trace['source'] == 'simulation'
            assert trace['frames'][0]['shaft']['steps'] == 0
            assert all(f['shaft']['steps'] == 10 for f in trace['frames'][1:])
            duration = trace['frames'][-1]['time']
            mean = sum(f['shaft']['positive_j'] for f in trace['frames']) / duration
            assert f'{mean:.2f}'.replace('.', ',') in choices.nth(index).locator('xpath=../..').inner_text()
        el('file').set_input_files(str(path))
        wait_text('message', 'Расхождений состояний 0')
        el('powerCases').wait_for(state='hidden')
        assert el('timeline').input_value() == '0'
        bad = {**trace, 'frames': trace['frames'][:2]}
        bad['frames'][1]['shaft']['steps'] = 8
        upload('file', 'broken.json', json.dumps(bad), 'application/json')
        wait_text('message', 'Некорректная работа серв в кадре 1')
        el('file').set_input_files(str(ROOT/'checks/indoor_trace.json'))
        wait_text('powerRun', 'по сохранённым кадрам')
        el('railDemo').click()
        wait_text('powerCut', 'ID 1 · 9,5 В · 0,901 с')
        assert el('railRows').locator('tr').count() == 4
        assert '10,3' in el('railRows').locator('tr').first.inner_text()
        path, hardware = save('rail.json')
        assert hardware['source'] == 'hardware' and len(hardware['frames']) == 45
        assert 'rail_dV=95' in hardware['capture_end'] and all('shaft' not in f for f in hardware['frames'])
        el('file').set_input_files(str(path))
        wait_text('powerCut', '9,5 В')
        upload('file', 'zero.json', json.dumps({**hardware, 'frames': []}), 'application/json')
        wait_text('message', 'до первого кадра')
        assert '9,5 В' in el('message').inner_text()

        el('meterExample').click()
        wait_text('meterTitle', '201 отсчётов')
        el('usableMah').fill('600')
        wait_text('meterRuntime', 'мин.')
        csv = 'time_s,voltage_v,current_a\n0,12,2\n1,12,2\n2,12,-2\n5,12,2\n6,12,2'
        el('meterGap').fill('1')
        upload('meterFile', 'signed.csv', csv, 'text/csv')
        wait_text('meterTitle', 'учтено 3,00 из 6,00 с · пропусков 1')
        assert '1,25 мА·ч' in el('meterEnergy').inner_text() and '0,14 мА·ч' in el('meterEnergy').inner_text()
        assert el('meterRuntime').inner_text() == ''
        upload('meterFile', 'bad.csv', csv.replace('2,12,-2', '1,12,-2'), 'text/csv')
        wait_text('meterError', 'строке 4')
        assert el('meterData').is_hidden()
        el('meterExample').click()
        el('railDemo').click()
        el('meterPlot').screenshot(path=str(ROOT/'checks/power_example.png'))
        page.set_viewport_size({'width': 390, 'height': 820})
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors, errors
        browser.close()
    print('Offline comparison, 2 ms work, saved and legacy traces, rail cutout, signed CSV, gaps and mobile width passed.')


if __name__ == '__main__':
    main()
