"""Exercise both school configurations in the offline release and the USB panel with a mock UART."""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright

root=Path(__file__).resolve().parents[1]
routes=json.loads((root/'checks/school_routes.json').read_text())['cases']
walks=json.loads((root/'checks/walk_loads.json').read_text())['trials']
def trial(name,style='smooth'):
    return next(r for r in walks if r['id']==name and r['style']==style)

def expected(profile):
    return next(r for r in routes if r['profile']==profile and r['mode']=='flat' and r['forward']==1)

with sync_playwright() as p:
    shells=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
    browser=p.chromium.launch(executable_path=shells[-1] if shells else None,args=['--use-angle=swiftshader','--enable-unsafe-swiftshader'])
    pg=browser.new_page(offline=True)
    errors=[];pg.on('pageerror',lambda e:errors.append(str(e)))
    lab=(root/'simulator/FS90_Lab.html').as_uri()
    pg.goto(lab+'#school')
    pg.wait_for_selector('#play:enabled')
    assert pg.input_value('#drive')=='school' and pg.inner_text('#simMass')=='188'
    assert pg.locator('#brain [value=feedback]').is_disabled()
    assert pg.input_value('#walkShape')=='smooth' and float(pg.input_value('#rate'))==.95
    pg.click('#trial')
    assert int(pg.inner_text('#dist'))==trial('flat')['x_mm']
    for i,joint in enumerate(trial('flat')['joints']):
        row=pg.locator('#channels tr').nth(i).locator('td')
        for col,key in [(4,'peak_mNm'),(5,'rms_mNm'),(6,'limited_pct')]:
            value=float(row.nth(col).inner_text().replace(',','.').strip(' %'))
            assert abs(value*(1 if col==6 else 1000)-joint[key])<(.055 if col==6 else .51)
    pg.select_option('#walkShape','classic');pg.click('#trial')
    assert float(pg.input_value('#rate'))==1.15 and int(pg.inner_text('#dist'))==expected('school')['x_mm']
    pg.select_option('#walkShape','smooth')
    for course,name in [('home','school_home15'),('yard','school_yard42')]:
        pg.click(f'[data-mode={course}]');pg.click('#trial')
        assert int(pg.inner_text('#dist'))==trial(name)['x_mm']
    pg.click('#trialLong');assert int(pg.inner_text('#dist'))==trial('school_long_yard42')['x_mm']
    assert 'Все четыре лапы за линией' in pg.inner_text('#routeStatus')
    pg.goto('about:blank');pg.goto(lab+'#feedback');pg.wait_for_selector('#play:enabled')
    assert pg.input_value('#drive')=='baseline' and pg.input_value('#walkShape')=='smooth'
    pg.click('#trial');assert int(pg.inner_text('#dist'))==trial('fb_flat')['x_mm']
    pg.click('[data-mode=step]');pg.select_option('#brain','feedback')
    assert pg.is_disabled('#walkShape') and pg.input_value('#walkShape')=='classic'
    pg.select_option('#brain','off');assert pg.input_value('#walkShape')=='smooth'
    pg.select_option('#drive','front');pg.select_option('#walkShape','classic');pg.click('[data-mode=step]')
    pg.select_option('#brain','feedback');pg.click('#trial')
    assert 'Все лапы наверху' in pg.inner_text('#stepStatus') and pg.inner_text('#simMass')=='196'
    pg.select_option('#drive','school');assert pg.input_value('#brain')=='off'
    pg.goto('about:blank');pg.goto(lab+'#school-front');pg.wait_for_selector('#play:enabled')
    assert pg.input_value('#drive')=='front' and pg.input_value('#brain')=='feedback'
    pg.add_init_script("""window.commands=[];
      const modern=location.hash!=='#legacy';
      let feed,profile=modern?'FRONT':'ALL',mode='OFF',program='LEGACY';
      Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>({
        open:async()=>{},close:async()=>{},readable:new ReadableStream({start(c){feed=c}}),
        writable:new WritableStream({write(bytes){
          const cmd=new TextDecoder().decode(bytes).trim();commands.push(cmd);
          if(cmd.startsWith('SENSE ')&&mode==='OFF')profile=cmd.slice(6);
          if(cmd==='PING')return;
          if(cmd==='ARM')mode='ARMED';if(cmd==='STOP'){mode='OFF';program='LEGACY';}
          if(cmd==='STAND')program='LEGACY';
          if(modern&&/^(TERRAIN |RUN |BOW$|PAW$|CROUCH$)/.test(cmd))program=cmd.split(' ')[0];
          let text='STATE '+mode+' OK 7.40\\nSENSE '+profile+'\\nGAIT NORMAL READY 0 0\\n';
          if(modern)text+='PROGRAM '+program+' USB 0 0\\nTIMING 42 310 20\\n';
          for(let j=0;j<8;j++){const active=profile==='ALL'||profile==='FRONT'&&[0,2].includes(j);
             text+='J '+j+' '+(active?'1000 -20.0':'- ?')+' '+(mode==='ARMED'?'4.0':'-')+'\\n';}
          feed.enqueue(new TextEncoder().encode(text));
        }})})}});""")
    panel=(root/'firmware/FS90_USB.html').as_uri()
    pg.goto(panel+'#legacy');pg.click('#open');pg.wait_for_selector('#applySense:enabled')
    assert pg.input_value('#pattern')=='classic' and pg.is_disabled('[data-cmd^=RUN]')
    pg.click('[data-cmd=ARM]');pg.wait_for_selector('[data-cmd^=WALK]:enabled')
    pg.click('[data-cmd^=WALK] >> nth=0');assert 'WALK 1.15 4 1' in pg.evaluate('commands')
    pg.click('#close')
    pg.goto(panel);pg.click('#open');pg.wait_for_selector('#applySense:enabled')
    pg.wait_for_function("document.querySelector('#pattern').value==='terrain'")
    assert pg.input_value('#sense')=='FRONT' and '310 мкс' in pg.inner_text('#timing')
    for profile in ('FRONT','NONE'):
        pg.select_option('#sense',profile);pg.click('#applySense');pg.click('[data-cmd=ARM]')
        pg.wait_for_function("state.textContent.startsWith('ARMED')")
        assert pg.is_disabled('#applySense')
        assert pg.is_disabled('[data-cmd^=AUTO]')==(profile=='NONE')
        assert pg.is_disabled('[data-cmd^=LEARN]')==(profile=='NONE')
        assert pg.locator('#rows tr').nth(1).locator('td').nth(2).inner_text()=='—'
        assert pg.locator('#rows tr').nth(0).locator('td').nth(2).inner_text()==('—' if profile=='NONE' else '-20.0')
        assert pg.input_value('#pattern')==('smooth' if profile=='NONE' else 'terrain')
        for button,args in [('WALK','1 0'),('TURN','0 1')]:
            pg.click(f'[data-cmd^={button}] >> nth=0')
            assert f"{'SMOOTH' if profile=='NONE' else 'TERRAIN'} 4 {args}" in pg.evaluate('commands')
            if profile=='FRONT':
                pg.wait_for_selector('[data-cmd^=RUN]:disabled');pg.click('[data-cmd=STAND]')
                pg.wait_for_selector('[data-cmd^=RUN]:enabled')
        for cmd in ('RUN 4','CROUCH','BOW','PAW'):
            pg.click(f'[data-cmd="{cmd}"]')
            pg.wait_for_selector('[data-cmd^=WALK]:disabled')
            assert cmd in pg.evaluate('commands') and 'USB' in pg.inner_text('#programInfo')
            pg.click('[data-cmd=STAND]');pg.wait_for_selector('[data-cmd^=WALK]:enabled')
        pg.wait_for_function("commands.includes('PING')")
        pg.click('[data-cmd^=CLIMB]');pg.click('#off')
        pg.wait_for_selector('#applySense:enabled')
        pg.select_option('#joint','1');assert pg.is_disabled('[data-action=mark0]')
        pg.select_option('#joint','2');assert pg.is_disabled('[data-action=mark0]')==(profile=='NONE')
    pg.click('#close');assert not errors
    browser.close()
print('Offline school and front profiles, 3D trials and mock USB firmware generations passed.')
