"""Measure real Three.js renders. Pass a Pages base URL, --width 375 or --baseline-ref <git SHA>."""
import argparse
import json
import math
import statistics
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path
from urllib.parse import urlparse

from playwright.sync_api import sync_playwright


ROOT = Path(__file__).resolve().parents[1]
HTML = {'compact': 'simulator/FS90_Lab.html', 'terrain': 'terrain_lab/Terrain_Lab.html'}
CASES = ('terrain-turn', 'terrain-forward', 'compact-forward')

# The built-in Three.js DevTools event supplies the renderer. Read matrices after
# the normal render call. Nothing is injected into the camera, controller or robot.
OBSERVER = """
window.cameraFrames = [];
window.__THREE_DEVTOOLS__ = new EventTarget();
window.__THREE_DEVTOOLS__.addEventListener('observe', ({detail: renderer}) => {
  if (!renderer.domElement || typeof renderer.render !== 'function') return;
  const render = renderer.render;
  let root, body, records;
  renderer.render = function(scene, camera) {
    const result = render.call(this, scene, camera);
    if (!this.domElement.closest('#stage') || !camera.isPerspectiveCamera) return result;
    if (!root) {
      const chassis = scene.getObjectByName('chassis') || scene.getObjectByName('body');
      if (!chassis) return result;
      const terrain = chassis.name === 'chassis';
      body = terrain ? chassis : chassis.parent;
      root = chassis.parent;
      records = [];
      root.traverse(part => {
        if (!part.isMesh || !part.name) return;
        if (terrain && !/^(chassis|(fl|fr|rl|rr)_(roll|hip|knee))$/.test(part.name)) return;
        if (!part.geometry.boundingBox) part.geometry.computeBoundingBox();
        const {min, max} = part.geometry.boundingBox, corners = [];
        for (const x of [min.x,max.x]) for (const y of [min.y,max.y]) for (const z of [min.z,max.z])
          corners.push(part.position.clone().set(x,y,z));
        records.push({part, corners});
      });
    }
    const point = body.position.clone(), projection = camera.projectionMatrix.clone().multiply(camera.matrixWorldInverse);
    let edge = 0, edgePart = '';
    for (const {part,corners} of records) {
      if (!part.visible) continue;
      const matrix = projection.clone().multiply(part.matrixWorld);
      let extent = 0;
      for (const corner of corners) {
        point.copy(corner).applyMatrix4(matrix);
        extent = Math.max(extent,Math.abs(point.x),Math.abs(point.y));
      }
      // A CAD part can be diagonal within its bounding box. Near an edge test the
      // actual vertices, so an empty corner can never be reported as a clipped leg.
      if (extent > .70) {
        extent = 0;
        const positions = part.geometry.getAttribute('position');
        for (let i=0; i<positions.count; i++) {
          point.fromBufferAttribute(positions,i).applyMatrix4(matrix);
          extent = Math.max(extent,Math.abs(point.x),Math.abs(point.y));
        }
      }
      if (extent > edge) { edge = extent; edgePart = part.name; }
    }
    const direction = camera.getWorldDirection(point);
    const azimuth = Math.atan2(direction.x,direction.z)*180/Math.PI;
    const elevation = Math.asin(direction.y)*180/Math.PI;
    const forward = point.set(1,0,0).transformDirection(body.matrixWorld);
    const bodyYaw = Math.atan2(-forward.z,forward.x)*180/Math.PI;
    window.cameraFrames.push({time:performance.now(),camera:camera.position.toArray(),
      body:body.getWorldPosition(point).toArray(),azimuth,elevation,bodyYaw,edge,edgePart});
    return result;
  };
});
"""


def page_url(base, model):
    return base.rstrip('/') + '/' + HTML[model] + '?course=flat' + ('#school' if model == 'compact' else '')


def load(page, url):
    if page.url == url:
        page.reload()
    else:
        page.goto(url)
    deadline = time.monotonic() + 50
    while not page.evaluate("document.querySelector('#play')?.disabled === false"):
        if time.monotonic() > deadline:
            raise TimeoutError(f'Play did not become available at {url}')
        time.sleep(.05)
    page.clock.run_for(480)


def start(page, case):
    selector = '#turnShoulders' if case == 'terrain-turn' else '#pad button:nth-child(2)' if case == 'terrain-forward' else '#play'
    page.locator(selector).evaluate('button => button.click()')


def make_trace(page, base, case):
    model = case.split('-')[0]
    load(page, page_url(base, model))
    page.evaluate('cameraFrames.length=0')
    start(page, case)
    origin = page.evaluate('performance.now()')
    for _ in range(12):
        page.clock.run_for(496)
    # update() can draw immediately as well as in RAF, keep the final render per timestamp.
    samples = page.evaluate('cameraFrames')
    frames = list({row['time'] - origin: row for row in samples if row['time'] > origin}.items())
    assert len(frames) == 372, f'{case}: expected 372 consecutive 16 ms renders, got {len(frames)}'
    assert all(right[0]-left[0] == 16 for left,right in zip(frames,frames[1:])), 'Irregular RAF sampling'
    # The button can be clicked between animation frames. Compare the first
    # rendered physics step to the first in the other run, regardless of that
    # initial sub-frame delay on a network-loaded page.
    first_tick = frames[0][0]
    assert 0 < first_tick <= 16, (case, first_tick)
    return [(ms - first_tick + 16, row) for ms, row in frames]


def metrics(trace):
    phase = [row for ms,row in trace if 1500 <= ms <= 5500]
    def span(values):
        return max(values) - min(values)

    # Z is lateral on the flat course. Remove the local 1.104 s mean to distinguish
    # stride oscillation from sustained progression or curve. Only complete windows.
    lateral = [row['camera'][2]*1000 for row in phase]
    residual = [lateral[i] - statistics.mean(lateral[i-34:i+35]) for i in range(34,len(lateral)-34)]
    worst = max((row for _,row in trace), key=lambda row:row['edge'])
    return {
        'camera_height_span_mm': span([row['camera'][1]*1000 for row in phase]),
        'camera_lateral_step_span_mm': span(residual),
        'camera_azimuth_span_deg': span([row['azimuth'] for row in phase]),
        'camera_elevation_span_deg': span([row['elevation'] for row in phase]),
        'body_forward_mm': (phase[-1]['body'][0]-phase[0]['body'][0])*1000,
        'body_yaw_span_deg': span([row['bodyYaw'] for row in phase]),
        'max_abs_ndc': worst['edge'], 'furthest_part': worst['edgePart'],
    }


def delta(a,b):
    return {
        'camera_mm': math.dist(a['camera'], b['camera'])*1000,
        'body_mm': math.dist(a['body'], b['body'])*1000,
        'azimuth_deg': (b['azimuth']-a['azimuth']+180)%360-180, 'elevation_deg': b['elevation']-a['elevation'],
    }


def gestures(page, base, model):
    url = page_url(base,model)
    load(page,url)
    canvas = page.locator('#stage canvas')
    canvas.evaluate("element => element.scrollIntoView({block:'center',behavior:'instant'})")
    box = canvas.bounding_box()
    x,y = box['x']+box['width']/2, box['y']+box['height']/2
    def pose():
        return page.evaluate('cameraFrames.at(-1)')
    def drag(button,dx,dy):
        initial = pose()
        page.mouse.move(x,y)
        page.mouse.down(button=button)
        page.mouse.move(x+dx,y+dy,steps=4)
        page.mouse.up(button=button)
        page.clock.run_for(384)
        return delta(initial,pose())

    pan = drag('right',30,-15)
    assert pan['camera_mm'] > 2 and abs(pan['azimuth_deg'])+abs(pan['elevation_deg']) < .05, pan
    page.clock.run_for(960)
    start_zoom = pose()
    page.mouse.move(x,y)
    page.mouse.wheel(0,-160)
    page.clock.run_for(224)
    zoom = delta(start_zoom,pose())
    assert zoom['camera_mm'] > 3, zoom
    orbit = drag('left',42,8)
    assert abs(orbit['azimuth_deg']) > 1, orbit

    # Start afresh so inertia from the preceding deliberate orbit has fully ended.
    load(page,url)
    follow = page.locator('#followCamera')
    assert follow.is_checked()
    follow.evaluate('input => input.click()')
    assert not follow.is_checked()
    before = pose()
    start(page,model+'-forward')
    page.clock.run_for(2112)
    stop = pose()
    fixed = delta(before, stop)
    assert fixed['camera_mm'] < .01 and fixed['body_mm'] > 5 and abs(fixed['azimuth_deg'])+abs(fixed['elevation_deg']) < .001, fixed
    follow.evaluate('input => input.click()')
    assert follow.is_checked()
    page.clock.run_for(1536)
    after = pose()
    resumed = delta(stop,after)
    assert resumed['camera_mm'] > 5 and after['edge'] < 1, (resumed, after['edge'], after['edgePart'])
    print(f'{model} gestures',json.dumps({k:round(v,2) for k,v in {
        'pan_mm':pan['camera_mm'],'zoom_mm':zoom['camera_mm'],'orbit_deg':orbit['azimuth_deg'],
        'fixed_camera_mm':fixed['camera_mm'],'fixed_body_mm':fixed['body_mm'],'resumed_camera_mm':resumed['camera_mm']
    }.items()}),flush=True)


def run(browser, base, width, baseline=False):
    page = browser.new_page(offline=urlparse(base).scheme == 'file', viewport={'width':width,'height':810},device_scale_factor=.67)
    page.add_init_script(OBSERVER)
    start_time = datetime(2026,1,1,tzinfo=timezone.utc)
    page.clock.install(time=start_time)
    page.clock.pause_at(start_time+timedelta(seconds=1))
    result={}
    for case in CASES:
        trace = make_trace(page,base,case)
        values = metrics(trace)
        print(f'{"baseline" if baseline else "current"} {case}',json.dumps({k:round(v,3) if isinstance(v,float) else v for k,v in values.items()}),flush=True)
        assert values['body_forward_mm'] > 50 and (case!='terrain-turn' or values['body_yaw_span_deg'] > 30), values
        if not baseline:
            assert values['camera_height_span_mm'] < .1 and values['camera_azimuth_span_deg'] < .01, values
            assert values['max_abs_ndc'] < 1, values
        result[case]=trace
    if not baseline:
        for model in ('terrain','compact'):
            gestures(page,base,model)
    page.close()
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base',nargs='?',default=ROOT.as_uri(),help='root of built pages (file or HTTP)')
    parser.add_argument('--baseline-ref',help='also compare against original self-contained HTML from a Git revision')
    parser.add_argument('--width',type=int,default=1220)
    args=parser.parse_args()
    cache=Path.home()/'Library/Caches/ms-playwright'
    shells=sorted(cache.glob('chromium_headless_shell-*/**/chrome-headless-shell'),key=lambda f:f.stat().st_mtime)
    angle=['--use-gl=angle','--use-angle=metal','--ignore-gpu-blocklist'] if sys.platform=='darwin' else ['--use-angle=swiftshader','--enable-unsafe-swiftshader']
    with sync_playwright() as p, tempfile.TemporaryDirectory() as tmp:
        browser=p.chromium.launch(executable_path=shells[-1] if shells else None,args=angle)
        old=None
        if args.baseline_ref:
            for rel in HTML.values():
                original=Path(tmp)/rel
                original.parent.mkdir(parents=True,exist_ok=True)
                original.write_bytes(subprocess.check_output(['git','show',f'{args.baseline_ref}:{rel}'],cwd=ROOT))
            old=run(browser,Path(tmp).as_uri(),args.width,baseline=True)
        base=args.base if urlparse(args.base).scheme else Path(args.base).resolve().as_uri()
        current=run(browser,base,args.width)
        if old:
            for case in CASES:
                assert len(old[case])==len(current[case])
                for (ms,a),(other_ms,b) in zip(old[case],current[case]):
                    assert ms==other_ms and math.dist(a['body'],b['body'])<1e-8 and abs(a['bodyYaw']-b['bodyYaw'])<1e-5, (case,ms,other_ms)
                assert metrics(current[case])['camera_lateral_step_span_mm']<metrics(old[case])['camera_lateral_step_span_mm'], case
        browser.close()
    print('Passed real-render camera checks.',flush=True)


if __name__=='__main__':
    main()
