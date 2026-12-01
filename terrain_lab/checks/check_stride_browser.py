"""Load the paired 18 degree demo, sync both replays, import it and the native F2 fixture."""
import hashlib
import json
import re
from pathlib import Path
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]


def check():
    with sync_playwright() as pw,TemporaryDirectory() as tmp:
        shells=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        b=pw.chromium.launch(executable_path=shells[-1] if shells else None,
            args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        p=b.new_page(offline=True,viewport={'width':1230,'height':840});p.set_default_timeout(120000)
        errors=[];p.on('pageerror',lambda e:errors.append(str(e)))
        el=lambda k:p.locator('#'+k)
        p.goto((ROOT/'Terrain_Lab.html').as_uri());p.locator('#play:enabled').wait_for()
        el('strideLab').locator('summary').click();el('strideDemo').click()
        p.wait_for_function("strideStatus.textContent.includes('впервые')")
        note=el('strideStatus').inner_text()
        trials=json.loads((ROOT/'checks/bank_stride.json').read_bytes())['rows']
        example=next(r for r in trials if r['config']['seed']==248510 and r['config']['height']==18)
        assert f"Шаг вверх · {example['runs']['bank-stride-v1']['max_lateral_mm']} мм сноса · маршрут пройден" in note,note
        at=el('timeline').input_value();assert el('strideSlip').is_visible()
        el('bankOld').click();assert el('timeline').input_value()==at and 'поправка направления шага' not in el('autoPlane').inner_text()
        el('bankNew').click();assert el('timeline').input_value()==at and 'поправка направления шага' in el('autoPlane').inner_text()
        assert 'мм/с' in el('strideSlip').inner_text()
        with p.expect_download() as saved:el('save').click()
        record=Path(tmp)/'run.json';saved.value.save_as(record)
        raw=json.loads(record.read_bytes())
        assert len(raw['frames'])==4000 and raw['config']['revision']=='bank-stride-v1'
        assert all(len(f['padSlip'])==4 for f in raw['frames'])
        el('file').set_input_files(record);p.wait_for_function("timeline.value==='0'")
        assert 'Расхождений состояний 0' in el('message').inner_text()
        el('file').set_input_files(ROOT/'checks/stride_example.json')
        p.wait_for_function("message.textContent.includes('Пересчитано кадров 601')")
        assert 'Расхождений состояний 0' in el('message').inner_text()
        err=float(re.search(r'разница целей ([\d,]+)',el('message').inner_text())[1].replace(',','.'))
        assert err<.01 and el('strideSlip').is_hidden()
        el('back').click();el('mode').select_option('yard');el('strideCurrent').click()
        assert 'Шаг вверх ·' in el('strideStatus').inner_text()
        assert not errors,errors
        b.close()
    paths=['lab/src/pad-slip.mjs','lab/src/app.mjs','lab/src/page.html','Terrain_Lab.html',
           'checks/check_stride_browser.py','checks/check_pad_slip.mjs','checks/stride_example.json']
    out=dict(physical_tests=0,sim_frames=len(raw['frames']),hardware_fixture_frames=601,max_fixture_delta_deg=err,
             same_time_comparison=True,demo=note,hashes={k:hashlib.sha256((ROOT/k).read_bytes()).hexdigest() for k in paths})
    (ROOT/'checks/stride_browser.json').write_text(json.dumps(out,indent=2,ensure_ascii=False)+'\n')
    print(note,err)


if __name__=='__main__':check()
