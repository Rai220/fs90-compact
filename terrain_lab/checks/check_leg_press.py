"""Check the shipped press experiment from ESP32 commands through USB, browser and native plate wrench."""
import hashlib
import json
import math
import re
import subprocess
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np
from playwright.sync_api import sync_playwright

from check_leg_test import ROOT, LEGS, ReplayPort, build_fixture, collect, timed_capture


def scale_balance(xml, record):
    """Independent force on the plate body, plus the vertical tip Jacobian at encoder poses."""
    m=mj.MjModel.from_xml_string(xml)
    d=mj.MjData(m)
    leg=record['leg'].lower()
    sole=m.geom('pad_'+leg).id
    site=m.site('tip_'+leg).id
    frame=m.geom_bodyid[m.geom('scale').id]
    mj.mj_forward(m,d)
    d.mocap_pos[0]=d.site_xpos[site]-[0,0,m.geom_size[sole,0]+.001+.008]
    mj.mj_forward(m,d)
    samples=record['samples']
    forces=[]
    for i,s in enumerate(samples):
        d.ctrl[:]=np.deg2rad(np.round(np.array(s['target'])*4096/360)*360/4096)
        for _ in range(10):
            v=d.qvel
            avail=np.minimum(.7,2.942*.875*np.maximum(0,1-np.abs(v)/(4.71*.875)))
            m.actuator_forcerange[:,0]=np.where(v<0,-avail,-.7)
            m.actuator_forcerange[:,1]=np.where(v>0,avail,.7)
            mj.mj_step(m,d)
        mj.mj_forward(m,d)
        mj.mj_rnePostConstraint(m,d)
        forces.append(-d.cfrc_ext[frame,5])
    disagreement=max(abs(f-s['vertical_n']) for f,s in zip(forces,samples))
    assert disagreement<.002,disagreement
    hold=[(f,s) for f,s in zip(forces,samples) if 1600000<=s['us']<2800000]
    assert len(hold)==60
    jac=np.zeros((3,3));arms=[]
    for _,s in hold:
        d.qpos[:]=np.deg2rad(s['measured'])
        mj.mj_forward(m,d)
        mj.mj_jacSite(m,d,jac,None,site)
        arms.append(abs(jac[2])*1000)
    assert forces[0]==0 and forces[-1]==0
    return np.median([f for f,_ in hold]),np.median(arms,axis=0),disagreement


def main():
    report={'physical_tests':0,'runs':[]}
    with tempfile.TemporaryDirectory() as tmp,sync_playwright() as playwright:
        path=Path(tmp)
        sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
        if not sdk.is_dir():sdk=ROOT/'checks/fixtures/ftservo'
        exe=build_fixture(path,sdk)
        def run(case):
            return subprocess.check_output([exe,'press_'+case],text=True).splitlines()
        def capture(leg,lines):
            rec={'leg':leg,'samples':[],'test':'press','source':'fixture','format':'terrain-leg-1'}
            port=ReplayPort(lines)
            collect(port,rec)
            assert 'LEGPRESS '+leg in port.commands
            return rec
        commands={leg:capture(leg,run(leg)) for leg in LEGS}
        lines=run('FL')
        report['usb']=timed_capture(path,lines,True)
        for case,why in [('jam','leg tracking id=12'),('voltage','leg voltage id=10'),('heartbeat','leg USB heartbeat'),('stop','leg stop')]:
            assert capture('RR',run(case))['end']==why
        bad=ReplayPort([lines[0].replace('PRESS','LEG'),*lines[1:]])
        try:collect(bad,dict(leg='FL',samples=[],test='press'))
        except ValueError:assert bad.commands[-1]=='OFF'
        else:raise AssertionError('Wrong test acknowledged')
        shell=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=playwright.chromium.launch(executable_path=shell[-1] if shell else None,
                      args=['--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        page=browser.new_page(offline=True)
        errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.add_init_script("""const serialize=XMLSerializer.prototype.serializeToString;
          XMLSerializer.prototype.serializeToString=function(doc){
            const xml=serialize.call(this,doc);if(xml.includes('name="scale"'))window.plateXml=xml;return xml;
          };""")
        page.goto((ROOT/'Terrain_Lab.html').as_uri());page.click('#openLeg:enabled')
        page.wait_for_function("legInfo.textContent.includes('Шаг завершён')")
        page.select_option('#legCondition','scale')
        def save():
            with page.expect_download() as event:page.click('#legSave')
            return json.loads(Path(event.value.path()).read_text())
        def upload(rec):
            page.locator('#legFile').set_input_files(dict(name='leg.json',mimeType='application/json',buffer=json.dumps(rec).encode()))
        for leg in LEGS:
            for shoulder in ('printed','metal'):
                page.select_option('#legSide',leg);page.select_option('#legShoulder',shoulder);page.click('#legRun')
                page.wait_for_function("legInfo.textContent.includes('Проба завершена')")
                rec=save()
                assert rec['leg']==leg and rec['test']=='press' and rec['shoulder']==shoulder and rec['end']=='leg complete'
                frames=rec['samples']
                assert len(frames)==len(commands[leg]['samples'])==201
                assert max(abs(a-b) for u,v in zip(frames,commands[leg]['samples']) for a,b in zip(u['target'],v['target']))<.006
                median,arms,delta=scale_balance(page.evaluate('plateXml'),rec)
                text=page.inner_text('#legPlateau').replace(',','.')
                values=[float(x) for x in re.findall(r'\d+(?:\.\d+)?',text)]
                assert abs(median-values[0])<.006 and max(abs(arms-values[2:5]))<.08
                assert max(abs(arms*median/1000-values[5:8]))<.001
                assert 3<median<6 and not page.locator('#legWeigh').is_visible()
                report['runs'].append(dict(leg=leg,shoulder=shoulder,hold_n=round(median,4),
                    lever_mm=np.round(arms,3).tolist(),peak_n=round(max(s['vertical_n'] for s in frames),4),
                    max_force_difference_n=round(delta,7)))
        # Emulate an imported physical capture only in this UI test. Never publish as measured data.
        serial=dict(commands['FL'],source='serial',shoulder='printed')
        upload(serial);page.wait_for_selector('#legWeigh:visible')
        page.fill('#legGrams','400');assert '3,92 Н' in page.inner_text('#legPlateau')
        annotated=save();assert annotated['scale_g']==400 and annotated['samples']==serial['samples']
        upload(annotated);page.wait_for_function("legGrams.value==='400'&&legPlateau.textContent.includes('3,92 Н')")
        page.fill('#legGrams','-3');assert page.is_disabled('#legSave')
        for bad in [dict(serial,scale_g=-3),dict(annotated,source='fixture'),dict(annotated,samples=serial['samples'][:12],end='leg stop')]:
            upload(bad);page.wait_for_selector('#legError:visible');assert page.is_disabled('#legSave')
        moving=json.loads(json.dumps(annotated));moving['samples'][100]['measured'][0]+=2
        upload(moving);page.wait_for_function("legError.textContent.includes('стабильное')")
        upload(dict(serial,samples=serial['samples'][:12],end='leg stop'))
        page.wait_for_function("legInfo.textContent.includes('leg stop')")
        assert not page.locator('#legWeigh').is_visible()
        assert not errors,errors
        browser.close()
    names=['controller/include/LegTest.h','controller/leg-policy.cpp','controller/leg.py','controller/src/main.cpp','controller/Terrain_ESP32_4MB.bin','lab/leg-test.wasm','lab/src/leg-fixture.mjs','lab/src/leg-panel.mjs','lab/src/vertical-reaction.mjs','lab/src/page.html','checks/press_route.json','Terrain_Lab.html','checks/check_leg_press.py']
    report['sha256']={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names}
    (ROOT/'checks/leg_press.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report['runs'])
if __name__=='__main__':main()
