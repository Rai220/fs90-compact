"""Exercise the one-leg fixture in the delivered offline page; compare every command with the firmware."""
import hashlib
import json
import math
import tempfile
from pathlib import Path
import subprocess
from playwright.sync_api import sync_playwright

from check_control_cycle import ROOT, build_fixture
from leg import LEGS, decode


def main():
    geometries=json.loads((ROOT/'lab/src/geometry.json').read_text())['legs']
    def toe(leg,q):
        g=geometries[LEGS.index(leg)];roll,hip,knee=(math.radians(a+b) for a,b in zip(g['home_deg'],q))
        a,b=g['length_mm'];offset=g['lateral_mm'];reach=a*math.cos(hip)+b*math.cos(hip+knee)+g['hip_drop_mm']
        return (a*math.sin(hip)+b*math.sin(hip+knee),offset*math.cos(roll)+reach*math.sin(roll),
                reach*math.cos(roll)-offset*math.sin(roll))
    report=dict(physical_tests=0,runs=[])
    with tempfile.TemporaryDirectory() as tmp,sync_playwright() as p:
        sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
        if not sdk.is_dir():sdk=ROOT/'checks/fixtures/ftservo'
        exe=build_fixture(Path(tmp),sdk)
        cache=Path.home()/'Library/Caches/ms-playwright'
        shells=sorted(cache.glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        b=p.chromium.launch(executable_path=shells[-1] if shells else None,
                args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=b.new_page(offline=True,viewport={'width':1220,'height':850});errors=[]
        pg.on('pageerror',lambda e:errors.append(str(e)))
        pg.goto((ROOT/'Terrain_Lab.html').as_uri());pg.locator('#openLeg:enabled').click()
        pg.wait_for_function("legInfo.textContent.includes('Шаг завершён')")
        assert pg.locator('#legShoulder').input_value()=='printed'
        for leg in LEGS:
            firmware=[]
            lines=subprocess.check_output([exe,'leg_'+leg],text=True).splitlines()
            for line in lines:
                if line.startswith('L1 '):firmware.append(decode(line,leg,len(firmware),firmware[-1]['us'] if firmware else -1))
            for shoulder in ('metal','printed'):
                pg.locator('#legShoulder').select_option(shoulder)
                for condition in ('free','roll','hip','knee'):
                    pg.locator('#legSide').select_option(leg);pg.locator('#legCondition').select_option(condition);pg.locator('#legRun').click()
                    assert not pg.locator('#legError').is_visible()
                    with pg.expect_download() as event:pg.locator('#legSave').click()
                    record=json.loads(Path(event.value.path()).read_text())
                    f=record['samples'];idx=LEGS.index(leg)
                    assert record['source']=='simulation' and record['leg']==leg and record['shoulder']==shoulder
                    assert len(f)==201 if condition=='free' else 1<len(f)<201
                    fault={'free':0,'roll':1,'hip':2,'knee':3}[condition]
                    assert f[-1]['fault']==fault and record['end']==('leg tracking id='+str(3*idx+fault) if fault else 'leg complete')
                    target_error=max(max(abs(a-b) for a,b in zip(x['target'],y['target'])) for x,y in zip(f,firmware))
                    site_error=max(math.dist(toe(leg,x['measured']),x['site']) for x in f)
                    lift=max(toe(leg,[0,0,0])[2]-toe(leg,x['measured'])[2] for x in f)
                    max_error=max(math.dist(toe(leg,x['measured']),toe(leg,x['target'])) for x in f)
                    assert target_error<.006 and site_error<.5,(leg,condition,target_error,site_error)
                    if not fault:assert 20<lift<24 and max_error<3
                    report['runs'].append(dict(leg=leg,condition=condition,shoulder=shoulder,
                        peak_moments_nm=[round(max(abs(sample['moment'][j]) for sample in f),6) for j in range(3)],samples=len(f),end=record['end'],
                        end_s=f[-1]['us']/1e6,lift_mm=round(lift,3),peak_foot_error_mm=round(max_error,3),
                        cad_encoder_error_mm=round(site_error,3),firmware_setpoint_error_deg=round(target_error,5)))
        pg.locator('#legPlay').click();pg.wait_for_function("Number(legCursor.value)>5&&Number(legCursor.value)<60")
        pg.locator('#legPlay').click()
        def upload(value):
            pg.locator('#legFile').set_input_files(dict(name='test.json',mimeType='application/json',buffer=json.dumps(value).encode()))
        fixture=json.loads((ROOT/'checks/leg_example.json').read_text())
        upload(fixture);pg.wait_for_function("legInfo.textContent.includes('имитация шины')")
        assert pg.locator('#legLoadLabel').inner_text()=='LOAD' and '12' in pg.locator('#legInfo').inner_text()
        pg.locator('#legCursor').fill('14');pg.locator('#legCursor').dispatch_event('input')
        assert pg.locator('#legTime').inner_text()=='0,30 с'
        assert 'В' in pg.locator('#legRows tr').first.inner_text()
        assert 'тип плеча не записан' in pg.locator('#legInfo').inner_text()
        upload(dict(fixture,shoulder='printed'));pg.wait_for_function("legInfo.textContent.includes('печатное плечо')")
        assert pg.locator('#legShoulder').input_value()=='printed'
        bad=dict(fixture,end='leg complete');upload(bad);pg.wait_for_selector('#legError:visible')
        assert not pg.locator('#legOutput').is_visible() and pg.locator('#legSave').is_disabled()
        upload(dict(fixture,samples=[],end='leg feedback id=11'))
        pg.wait_for_function("!legError.textContent||legInfo.textContent.includes('ID 11')")
        assert not pg.locator('#legOutput').is_visible()
        pg.set_viewport_size({'width':390,'height':820})
        pg.locator('#legCondition').select_option('free');pg.locator('#legRun').click()
        assert pg.locator('#legDialog').evaluate('(e)=>e.scrollWidth<=e.clientWidth+1')
        pg.keyboard.press('Escape');assert not pg.locator('#legDialog').is_visible()
        pg.locator('#openLeg').click();pg.wait_for_selector('#legOutput:visible')
        pg.locator('#legClose').click();assert not pg.locator('#legDialog').is_visible()
        assert not errors,errors
        b.close()
    for leg in LEGS:
        a,b=[r for r in report['runs'] if r['leg']==leg and r['condition']=='free']
        assert abs(a['peak_moments_nm'][0]-b['peak_moments_nm'][0])>0.0001
    names=['lab/src/shoulder-hulls.json','mechanics/shoulder_fixture.glb','lab/src/shoulder-inertia.json','lab/leg-test.wasm','lab/src/leg-fixture.mjs','lab/src/leg-panel.mjs','lab/src/view.mjs','lab/src/page.html',
           'lab/src/world.mjs','lab/src/geometry.json','lab/src/inertia.json','controller/include/LegTest.h']
    report['sha256']={s:hashlib.sha256((ROOT/s).read_bytes()).hexdigest() for s in names}
    (ROOT/'checks/leg_fixture.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report['runs'][:4],indent=2))
if __name__=='__main__':main()
