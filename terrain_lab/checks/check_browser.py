from playwright.sync_api import sync_playwright
from pathlib import Path
import json,tempfile
from check_control_cycle import run_checks
root=Path(__file__).resolve().parents[1];errors=[]
with sync_playwright() as p:
 cache=Path.home()/'Library/Caches/ms-playwright'
 candidates=sorted(cache.glob('chromium_headless_shell-*/**/chrome-headless-shell'),key=lambda f:f.stat().st_mtime)
 exe=candidates[-1] if candidates else None
 b=p.chromium.launch(executable_path=exe,headless=True,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
 ctx=b.new_context(offline=True,viewport={'width':1248,'height':840});pg=ctx.new_page()
 pg.on('pageerror',lambda e:errors.append(str(e)));pg.set_default_timeout(18000)
 pg.goto((root/'Terrain_Lab.html').as_uri());pg.wait_for_selector('#play:enabled')
 pg.locator('#packGrams').evaluate("e=>{e.value='';e.dispatchEvent(new Event('change'))}")  # Archived dynamics.
 pg.locator('#armStart').select_option('')  # Archived route condition.
 assert pg.locator('#shoulder').input_value()=='printed' and pg.locator('#shownM').inner_text()=='1,35'
 pg.locator('#shoulder').select_option('legacy')
 assert pg.locator('#scanMs').input_value()=='5' and pg.locator('#hz').input_value()=='0' and pg.locator('#adaptive').input_value()=='bank-stop'
 assert 'В опоре 4 из 4' in pg.locator('#supportStats').inner_text()
 pg.screenshot(path='/tmp/terrain-lab-scene.png');pg.locator('#trial').click()
 assert 'четыре' in pg.locator('#message').inner_text(),pg.locator('#message').inner_text()
 assert pg.locator('#joints tr').count()==12
 with pg.expect_download() as file: pg.locator('#save').click()
 trace='/tmp/terrain-browser-trace.json';file.value.save_as(trace)
 pg.locator('#file').set_input_files(trace);pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
 assert 'состояний 0' in pg.locator('#message').inner_text(),pg.locator('#message').inner_text()
 pg.locator('#timeline').fill('300');pg.locator('#timeline').dispatch_event('input');assert '6,00' in pg.locator('#tm').inner_text()
 pg.locator('#back').click();pg.locator('#scanKind').select_option('instant');pg.locator('#hz').select_option('0.85');pg.locator('#mode').select_option('gravel');pg.locator('#step').click();assert pg.locator('#tm').inner_text()=='0,02 с'
 pg.locator('#mode').select_option('flat');pg.locator('#fault').select_option('restrained');pg.locator('#trial').click();print('restraint',pg.locator('#brain').inner_text(),pg.locator('#dist').inner_text())
 pg.locator('#fault').select_option('imu');pg.locator('#trial').click();print('imu',pg.locator('#brain').inner_text())
 pg.keyboard.press('KeyQ');assert pg.locator('#pad button').nth(0).get_attribute('aria-pressed')=='true'
 pg.set_viewport_size({'width':390,'height':800});assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth')
 pg.locator('#file').set_input_files(str(root/'checks/indoor_trace.json'));pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
 assert 'состояний 0' in pg.locator('#message').inner_text()
 print('saved route replay',pg.locator('#message').inner_text())
 pg.locator('#back').click();pg.locator('#mode').select_option('home')
 pg.locator('#fault').select_option('none');pg.locator('#seed').fill('223');pg.locator('#seed').press('Enter')
 pg.locator('#pad button').nth(1).click()
 pair=next(x for x in json.loads((root/'checks/clearance_trials.json').read_text())['runs'] if x['config']['seed']==223)
 for revision,report in [('before',pair['before']),('prior-step',pair['current'])]:
  pg.locator('#adaptive').select_option(revision);pg.locator('#trial').click()
  status=pg.locator('#message').inner_text()
  assert ('Маршрут пройден.' in status)==report['passed'] and str(report['max_lateral_mm'])+' мм' in status,status
  assert pg.locator('#trackWrap').is_visible()
  print('223',revision,status)
 pg.locator('#variation').select_option('varied');pg.locator('#trial').click()
 with pg.expect_download() as file: pg.locator('#save').click()
 with open(file.value.path()) as f: assert json.load(f)['config']['varied']
 # Match a fresh varied run with non-default mass, bus voltage, sill height and laser offsets.
 fresh=json.loads((root/'checks/terrain_validation.json').read_text())['runs'][7]
 conf=fresh['settings']
 settings_panel = pg.locator('aside').get_by_text('Масса, питание и дальномеры', exact=True)
 settings_panel.click()
 for id in ['mass','voltage','downBias','frontBias']:
  pg.locator('#'+id).select_option(str(conf[id]))
 for id,key in [('seed','seed'),('level','height')]:
  pg.locator('#'+id).fill(str(conf[key]));pg.locator('#'+id).press('Enter')
 pg.locator('#trial').click();out=pg.locator('#message').inner_text()
 assert ('Маршрут пройден.' in out)==fresh['passed'] and str(fresh['max_lateral_mm'])+' мм' in out,out
 with pg.expect_download() as file:pg.locator('#save').click()
 with open(file.value.path()) as f: captured=json.load(f)['config']
 assert all(captured[k]==v for k,v in conf.items()),(captured,conf)
 print('fresh route',conf['seed'],out)
 pg.locator('#biasedSill').click()
 regression=next(r for r in json.loads((root/'checks/range_reference.json').read_text())['pairs'] if r['config']['seed']==269)
 for ui,key in [('before-range','prior'),('prior-step','current')]:
  pg.locator('#adaptive').select_option(ui);pg.locator('#trial').click()
  message=pg.locator('#message').inner_text();expected=regression[key]
  assert ('Маршрут пройден.' in message)==expected['passed'] and str(expected['max_lateral_mm'])+' мм' in message,message
  with pg.expect_download() as file:pg.locator('#save').click()
  trace_path=file.value.path()
  with open(trace_path) as f: trace=json.load(f)
  assert trace['config']['seed']==269 and trace['config']['revision']==('support-balance-v1' if key=='current' else 'before-range-reference')
  if key=='prior':trace['config']['revision']='current'  # Last release used this identifier for the archived controller.
  pg.locator('#file').set_input_files({'name':'range.json','mimeType':'application/json','buffer':json.dumps(trace).encode()})
  pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
  assert 'состояний 0' in pg.locator('#message').inner_text()
  if key=='current':
   pg.locator('#timeline').fill(str(round(expected['diagnostic']['first_high_step']['time_s']*50)));pg.locator('#timeline').dispatch_event('input')
   assert 'Подъём относительно' in pg.locator('#brain').inner_text() and 'Подъём от фона' in pg.locator('#sensor').inner_text()
  pg.locator('#back').click()
  print('269',key,message)
 banks=json.loads((root/'checks/support_trials.json').read_text())['pairs']
 pg.locator('#driftTest').click();pg.locator('#trial').click()
 case=next(p for p in banks if p['group']=='sill')['current']
 assert 'Маршрут пройден.' in pg.locator('#message').inner_text() and str(case['max_lateral_mm'])+' мм' in pg.locator('#message').inner_text()
 pg.locator('#bankTest').click()
 for ui,key,height in [('before-balance','before',12),('prior-step','current',12),('prior-step','current',-12)]:
  report=next(p[key] for p in banks if p['group']=='bank' and p['config']['height']==height and p['config']['seed']==12)
  pg.locator('#level').fill(str(height));pg.locator('#level').press('Enter')
  pg.locator('#adaptive').select_option(ui);pg.locator('#trial').click()
  assert pg.locator('#tm').inner_text()==('%.2f с'%report['seconds']).replace('.',',')
  status=pg.locator('#message').inner_text()
  assert ('Маршрут пройден.' in status)==report['passed'] and f"{report['max_lateral_mm']} мм" in status,status
  if key=='before':
   assert report['cutout']['joint']==5 and 'Передняя правая · колено' in pg.locator('#status').inner_text()
   assert pg.locator('#step').is_disabled() and pg.locator('#play').is_disabled()
   with pg.expect_download() as saved:pg.locator('#save').click()
   with open(saved.value.path()) as f: trace=json.load(f)
   assert trace['config']['revision']=='range-reference-v1'
   pg.locator('#file').set_input_files({'name':'old.json','mimeType':'application/json','buffer':json.dumps(trace).encode()})
   pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
   assert 'состояний 0' in pg.locator('#message').inner_text() and not pg.locator('#attitude').is_visible()
   pg.locator('#back').click();pg.locator('#reset').click();assert pg.locator('#step').is_enabled()
  else:
   assert pg.locator('#step').is_enabled() and pg.locator('#attitude').is_visible()
   caption=pg.locator('#attitudeText').inner_text()
   import re
   angle=float(re.search(r'опора \(зелёная\) ([-0-9,]+)°',caption)[1].replace(',','.'))
   assert abs(angle-height)<4,caption
   if height<0:pg.locator('#attitude').screenshot(path='/tmp/terrain-lab-attitude.png')
  print('bank',height,key,status)
 # Exercise the sensor-bus model through a normal run and a terminal missed deadline.
 pg.locator('#bankTest').click()
 pg.locator('#scanKind').select_option('single');pg.locator('#trial').click()
 bus=json.loads((root/'checks/bus_trials.json').read_text())
 expected=bus['pairs'][1]['profiles']['5']
 assert str(expected['max_lateral_mm'])+' мм' in pg.locator('#message').inner_text()
 pg.locator('#scanMs').fill('19');pg.locator('#scanMs').press('Enter');pg.locator('#trial').click()
 assert 'до отправки цели' in pg.locator('#brain').inner_text() and pg.locator('#step').is_disabled()
 # Decode the real C++ packet from a host-run firmware loop, then verify a browser round trip.
 with tempfile.TemporaryDirectory() as tmp:
  capture=Path(tmp)/'cycle.json';fault=Path(tmp)/'fault.json';run_checks(capture,fault)
  pg.locator('#file').set_input_files(str(capture))
  pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано кадров 25')")
  assert 'состояний 0' in pg.locator('#message').inner_text()
  pg.locator('#timeline').fill('16');pg.locator('#timeline').dispatch_event('input')
  assert '19,75 мс' in pg.locator('#cycleInfo').inner_text() and 'опрос 12 серв 2,67 мс' in pg.locator('#cycleInfo').inner_text()
  assert pg.locator('#joints tr').first.locator('td').nth(3).inner_text()=='-10'
  assert pg.locator('#joints tr').first.locator('td').nth(4).inner_text()=='10,3 / 27'
  assert not pg.locator('#modelBudget').is_visible()
  assert not pg.locator('#supportPlot').is_visible() and 'не измеряются' in pg.locator('#supportStats').inner_text()
  with pg.expect_download() as saved:pg.locator('#save').click()
  with open(saved.value.path()) as f: exported=json.load(f)
  original=json.loads(capture.read_text())
  assert exported['frames']==original['frames'] and exported['capture_end']==original['capture_end']
  assert exported['feedback_bus']=='group' and 'групповой' in pg.locator('#hardware').inner_text()
  assert '2,675 мс' in pg.locator('#timingSummary').inner_text()
  pg.locator('#useSlow').click()
  assert pg.locator('#scanKind').input_value()=='reply' and pg.locator('#scanMs').input_value()=='2.675'
  pg.locator('#hz').select_option('0.65');pg.locator('#trial').click()
  with pg.expect_download() as file:pg.locator('#save').click()
  with open(file.value.path()) as f: configured=json.load(f)
  assert configured['config']['scanMs']==2.675 and configured['config']['groupSample']=='reply' and all(f['command']['hz']==.65 for f in configured['frames'])
  pg.locator('#scanKind').select_option('request')
  assert pg.locator('#scanMs').input_value()=='2.675'
  pg.locator('#hz').select_option('0');pg.locator('#trial').click()
  with pg.expect_download() as file:pg.locator('#save').click()
  with open(file.value.path()) as f: automatic=json.load(f)
  rates=[f['command']['hz'] for f in automatic['frames']]
  assert min(rates)<.7 and max(rates)>.84 and all(f['command']['requestedHz']==0 for f in automatic['frames'])
  pg.locator('#file').set_input_files({'name':'automatic.json','mimeType':'application/json','buffer':json.dumps(automatic).encode()})
  pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
  assert 'состояний 0' in pg.locator('#message').inner_text() and '0,0000°' in pg.locator('#message').inner_text()
  pg.locator('#file').set_input_files(str(fault))
  pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано кадров 35')")
  pg.locator('#findLag').click()
  assert pg.locator('#joint').input_value()=='2' and pg.locator('#timeline').input_value()=='15'
  assert '1 из 20' in pg.locator('#angleReadout').inner_text() and not pg.locator('#modelBudget').is_visible()
  del original['frames'][2]['cycle']
  pg.locator('#file').set_input_files({'name':'bad.json','mimeType':'application/json','buffer':json.dumps(original).encode()})
  pg.wait_for_function("document.querySelector('#message').textContent.includes('кадре 2')")
  original.update(frames=[],capture_end='servo feedback/power/temperature id=7')
  pg.locator('#file').set_input_files({'name':'early.json','mimeType':'application/json','buffer':json.dumps(original).encode()})
  pg.wait_for_function("document.querySelector('#message').textContent.includes('до первого кадра')")
  assert 'id=7' in pg.locator('#message').inner_text()
 assert pg.locator('#modelBudget').is_visible() and not pg.locator('#cycleInfo').is_visible()
 if not pg.locator('#loadedBank').is_visible():settings_panel.click()
 loaded=json.loads((root/'checks/support_step.json').read_text())['pairs']
 for button,mode in [('loadedBank','incline'),('loadedYard','yard')]:
  expected=next(p for p in loaded if p['series']=='diagnosis' and p['config']['seed']==14177 and p['config']['mode']==mode and p['before']['cutout'])
  pg.locator('#'+button).click()
  assert pg.locator('#seed').input_value()=='14177' and pg.locator('#scanKind').input_value()=='reply' and pg.locator('#hz').input_value()=='0'
  pg.locator('#trial').click()
  assert 'Маршрут пройден.' in pg.locator('#message').inner_text() and str(expected['current']['max_lateral_mm'])+' мм' in pg.locator('#message').inner_text()
  assert not pg.locator('#findLag').is_visible()
  pg.locator('#adaptive').select_option('prior-step');pg.locator('#trial').click()
  assert pg.locator('#findLag').is_visible()
  pg.locator('#findLag').click()
  expected_joint=expected['before']['cutout']['joint']
  assert int(pg.locator('#joint').input_value())==expected_joint
  assert '1 из 20' in pg.locator('#angleReadout').inner_text()
  assert abs(float(pg.locator('#tm').inner_text().split()[0].replace(',','.'))-expected['before']['pre_cutout'][0]['time'])<1e-5
  pg.locator('#timeline').fill(pg.locator('#timeline').get_attribute('max'));pg.locator('#timeline').dispatch_event('input')
  assert '20 из 20' in pg.locator('#angleReadout').inner_text()
  pg.locator('#back').click()
 pg.locator('#file').set_input_files(str(root/'checks/loaded_bank_trace.json'))
 pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
 assert 'не сохранены' in pg.locator('#supportStats').inner_text() and not pg.locator('#supportPlot').is_visible()
 assert 'состояний 0' in pg.locator('#message').inner_text() and '0,0000°' in pg.locator('#message').inner_text()
 pg.locator('#back').click();pg.locator('#mode').select_option('incline')
 assert pg.locator('#bankStart').input_value()=='surface'
 pg.locator('#adaptive').select_option('1');pg.locator('#scanKind').select_option('single')
 pg.locator('#level').fill('-20');pg.locator('#level').press('Enter')
 pg.locator('#seed').fill('19037');pg.locator('#seed').press('Enter')
 steep=next(p for p in loaded if p['series']=='extended' and p['config']['seed']==19037 and p['config']['height']==-20)
 for start,profile in [('surface','current'),('legacy','legacy_start')]:
  pg.locator('#bankStart').select_option(start);pg.locator('#trial').click()
  assert pg.locator('#tm').inner_text()==('%.2f с'%steep[profile]['seconds']).replace('.',',')
  if steep[profile]['seconds']<.006:
   pg.locator('#save').click()
   assert 'до первого полного опроса' in pg.locator('#message').inner_text()
   continue
  with pg.expect_download() as f:pg.locator('#save').click()
  with open(f.value.path()) as file:data=json.load(file)
  assert data['config']['bankStart']==start
  pg.locator('#file').set_input_files({'name':'steep.json','mimeType':'application/json','buffer':json.dumps(data).encode()})
  pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
  assert '0,0000°' in pg.locator('#message').inner_text()
  pg.locator('#back').click()
 pg.reload();pg.wait_for_selector('#play:enabled');settings_panel.click()
 pg.locator('#packGrams').evaluate("e=>{e.value='';e.dispatchEvent(new Event('change'))}")  # Archived dynamics.
 pg.locator('#armStart').select_option('')  # Archived route condition.
 pg.locator('#benchExample').click()
 assert 'Демонстрационные данные' in pg.locator('#benchStats').inner_text() and pg.locator('#applyBench').is_enabled()
 pg.locator('#applyBench').click()
 assert pg.locator('#voltage').is_disabled() and 'демонстрационные данные' in pg.locator('#budgetKind').inner_text()
 pg.locator('#trial').click()
 compared=next(r['profiles'] for r in json.loads((root/'checks/bench.json').read_text())['printed_runs'] if r['config']['mode']=='home')
 msg=pg.locator('#message').inner_text()
 assert 'с ограничениями '+str(compared['example']['forward_mm'])+' мм' in msg and 'с расчётным приводом '+str(compared['nominal']['forward_mm'])+' мм' in msg
 with pg.expect_download() as f:pg.locator('#save').click()
 with open(f.value.path()) as file:trial=json.load(file)
 sample=json.loads((root/'checks/bench_example.json').read_text())
 assert trial['config']['servoBench']==sample
 pg.locator('#file').set_input_files({'name':'bench-run.json','mimeType':'application/json','buffer':json.dumps(trial).encode()})
 pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано')")
 assert '0,0000°' in pg.locator('#message').inner_text() and 'демонстрационные' in pg.locator('#budgetKind').inner_text()
 pg.locator('#back').click();pg.locator('#clearBench').click()
 # Use a test voltage between built-in presets, then reject an interrupted capture.
 changed={**sample,'samples':[{**s,'decivolts':108} for s in sample['samples']]}
 pg.locator('#benchFile').set_input_files({'name':'stand.json','mimeType':'application/json','buffer':json.dumps(changed).encode()})
 pg.wait_for_function("document.querySelector('#benchStats').textContent.includes('10,8')")
 pg.locator('#applyBench').click()
 assert pg.locator('#voltage').is_disabled() and pg.locator('#voltage').input_value()=='10.8'
 pg.locator('#benchFile').set_input_files({'name':'stopped.json','mimeType':'application/json','buffer':json.dumps({**changed,'end':'btest feedback'}).encode()})
 pg.wait_for_function("document.querySelector('#applyBench').disabled")
 assert 'прервано' in pg.locator('#benchStats').inner_text()
 pg.locator('#driftTest').click()
 assert pg.locator('#voltage').is_enabled() and pg.locator('#voltage').input_value()=='10.5' and pg.locator('#voltage [data-bench]').count()==0
 pg.locator('#steepBank').click();pg.locator('#trial').click()
 assert 'Маршрут пройден.' in pg.locator('#message').inner_text() and pg.locator('#adaptive').input_value()=='bank-stop'
 with pg.expect_download() as wide:pg.locator('#save').click()
 with open(wide.value.path()) as f: bank_run=json.load(f)
 assert bank_run['config']['revision']=='bank-stop-v1'
 pg.locator('#file').set_input_files({'name':'wide.json','mimeType':'application/json','buffer':json.dumps(bank_run).encode()})
 pg.wait_for_function("document.querySelector('#message').textContent.includes('Пересчитано кадров 900')")
 assert '0,0000°' in pg.locator('#message').inner_text()
 pg.locator('#back').click();pg.locator('#adaptive').select_option('1');pg.locator('#trial').click()
 assert 'Защита IMU' in pg.locator('#status').inner_text() and 'В опоре 1 из 4' in pg.locator('#supportStats').inner_text()
 with pg.expect_download() as saved:pg.locator('#save').click()
 with open(saved.value.path()) as f: bank=json.load(f)
 assert all(len(f['support'])==4 for f in bank['frames'])
 pg.locator('#beforeStop').click()
 assert int(pg.locator('#timeline').input_value())==len(bank['frames'])-26
 before_stop=pg.locator('#supportStats').inner_text()
 pg.locator('#file').set_input_files({'name':'bank.json','mimeType':'application/json','buffer':json.dumps(bank).encode()})
 pg.wait_for_function("document.querySelector('#timeline').value==='0'")
 pg.locator('#beforeStop').click()
 assert pg.locator('#supportStats').inner_text()==before_stop
 pg.locator('#supportPlot').screenshot(path='/tmp/dog-support-plot.png')
 bank['frames'][0]['support'][0][2]=-1
 pg.locator('#file').set_input_files({'name':'broken.json','mimeType':'application/json','buffer':json.dumps(bank).encode()})
 pg.wait_for_function("document.querySelector('#message').textContent.includes('Повреждён')")
 pg.locator('#steepBank').click();pg.locator('#brakeTest').click()
 assert pg.locator('#brakePair').is_visible()
 assert pg.locator('#brakeRows tr').count()==2
 brake=json.loads((root/'checks/braking.json').read_text())
 case=next(r for r in brake['cases'] if r['group']=='development' and r['config']['height']==18 and r['stop']==5)
 for i in (0,1):
  cells=pg.locator('#brakeRows tr').nth(i).locator('td')
  expected=case['profiles']['bank-stop'][str(2*i)]['score']['segments']
  for col in (0,1):
   assert cells.nth(col+1).inner_text()==('%.1f'%expected[col]['distance_mm']).replace('.',',')
  cells.first.locator('button').click()
  assert pg.locator('#timeline').input_value()=='250' and 'покрытие 100%' in pg.locator('#stopReading').inner_text()
 with pg.expect_download() as f:pg.locator('#save').click()
 with open(f.value.path()) as stream: saved_brake=json.load(stream)
 assert saved_brake['config']['stopTest']=={'stop_s':5,'noslip_iterations':2,'requested_hz':0,'adaptive':True}
 pg.locator('#file').set_input_files({'name':'stop.json','mimeType':'application/json','buffer':json.dumps(saved_brake).encode()})
 pg.wait_for_function("document.querySelector('#timeline').value==='0'")
 assert '0,0000°' in pg.locator('#message').inner_text() and 'итераций NoSlip после остановки 2' in pg.locator('#stopReading').inner_text()
 # Standalone existing ESP32 records have no ground-truth pose. Exercise a loss mid-hold.
 hardware=json.loads(json.dumps(saved_brake));hardware['source']='hardware';del hardware['config']['stopTest']
 for i,frame in enumerate(hardware['frames']):
  for key in ['support','qpos','effort']:frame.pop(key,None)
  if i==550:frame['out']['valid']&=~2
 pg.locator('#file').set_input_files({'name':'optics.json','mimeType':'application/json','buffer':json.dumps(hardware).encode()})
 pg.wait_for_function("document.querySelector('#stopReading').textContent.includes('следующие 10 с —')")
 assert not pg.locator('#brakePair').is_visible() and not pg.locator('#supportPlot').is_visible()
 assert not errors,errors
 print('offline Chromium passed');b.close()
