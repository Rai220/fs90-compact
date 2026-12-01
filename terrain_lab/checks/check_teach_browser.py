"""Compare the seven rendered 3D poses with independent forward kinematics in the offline page."""
import hashlib
import json
import math
from pathlib import Path
import re
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]
LEGS=('FL','FR','RL','RR')


def toe(g, q):
    roll,hip,knee=[math.radians(n+d) for n,d in zip(g['home_deg'],q)]
    a,b=g['length_mm']
    down=a*math.cos(hip)+b*math.cos(hip+knee)+g['hip_drop_mm']
    lateral=g['lateral_mm']
    return (a*math.sin(hip)+b*math.sin(hip+knee),
            lateral*math.cos(roll)+down*math.sin(roll),lateral*math.sin(roll)-down*math.cos(roll))


def main():
    legs=json.loads((ROOT/'lab/src/geometry.json').read_text())['legs']
    sample=json.loads((ROOT/'checks/teach_example.json').read_text())
    report=dict(physical_tests=0,guide_poses=0,recorded_poses=0,max_foot_error_mm=0)
    with sync_playwright() as p:
        cache=Path.home()/'Library/Caches/ms-playwright'
        shells=sorted(cache.glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=p.chromium.launch(executable_path=shells[-1] if shells else None,
            args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=browser.new_page(offline=True,viewport=dict(width=1220,height=850))
        errors=[];pg.on('pageerror',lambda err:errors.append(str(err)))
        pg.goto((ROOT/'Terrain_Lab.html').as_uri());pg.locator('#openLeg:enabled').click()
        pg.wait_for_function("legInfo.textContent.includes('Шаг завершён')")
        pg.locator('#legTeach').click()
        def check(leg,i,angles,raw):
            pg.locator('#teachStage').select_option(str(i))
            foot_text=pg.locator('#teachFoot').inner_text()
            delta=[float(v.replace(',','.')) for v in re.findall(r'(-?\d+,\d+) мм',foot_text)]
            g=legs[LEGS.index(leg)];target=[a-b for a,b in zip(toe(g,angles),toe(g,[0,0,0]))]
            err=math.dist(target,delta)
            assert err<.4,(leg,i,target,delta)
            report['max_foot_error_mm']=max(err,report['max_foot_error_mm'])
            for j,row in enumerate(pg.locator('#teachRows tr').all()):
                axis,position,adc=row.locator('td').all_text_contents()
                assert axis.endswith('ID '+str(1+3*LEGS.index(leg)+j))
                assert abs(float(position[:-1].replace(',','.'))-angles[j])<=.051
                assert adc==('—' if raw is None else str(raw[j]))
            assert pg.locator('#legStage canvas').is_visible() and pg.locator('#teachPanel').is_visible()
            assert all(not pg.locator('#'+id).is_visible() for id in ['legGraph','legControls','legCursor','legJointTable'])
        for leg in LEGS:
            pg.locator('#legSide').select_option(leg)
            for shoulder in ('metal','printed'):
                pg.locator('#legShoulder').select_option(shoulder)
                assert 'Ориентир CAD' in pg.locator('#legInfo').inner_text()
                for i in range(7):
                    check(leg,i,[12 if i==2*j+1 else 0 for j in range(3)],None)
                    report['guide_poses']+=1
        def upload(record):
            pg.locator('#legFile').set_input_files(dict(name='leg.json',mimeType='application/json',
                                                        buffer=json.dumps(record).encode()))
        upload(sample);pg.wait_for_function("legInfo.textContent.includes('имитацией приводов')")
        for i,raw in enumerate(sample['poses']):
            angles=[(x-z)*s*360/4096 for x,z,s in zip(raw,sample['zero'],sample['signs'])]
            check(sample['leg'],i,angles,raw);report['recorded_poses']+=1
        pg.locator('#teachStage').select_option('5')
        pg.set_viewport_size(dict(width=390,height=820))
        assert pg.locator('#legDialog').evaluate('(e)=>e.scrollWidth<=e.clientWidth+1')
        for bad,reason in [(dict(sample,signs=[1,1,1]),'не согласуется'),(dict(sample,end='incomplete'),'не подтверждено')]:
            upload(bad);pg.wait_for_function('(s)=>legError.textContent.includes(s)',arg=reason)
            assert not pg.locator('#legOutput').is_visible()
        pg.locator('#legRun').click();pg.wait_for_selector('#legGraph:visible')
        assert not pg.locator('#teachPanel').is_visible() and not errors,errors
        browser.close()
    report['max_foot_error_mm']=round(report['max_foot_error_mm'],3)
    names=['lab/src/teach-pose.mjs','lab/src/leg-panel.mjs','lab/src/leg-fixture.mjs','lab/src/geometry.json',
           'lab/src/view.mjs','lab/src/world.mjs','lab/src/page.html','checks/teach_example.json','Terrain_Lab.html','checks/check_teach_browser.py']
    report['hashes']={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in names}
    (ROOT/'checks/teach_browser.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report['guide_poses'],report['recorded_poses'],report['max_foot_error_mm'])


if __name__=='__main__':main()
