"""Compare the real UI, release policy, encoders and visible CAD in flat-floor manoeuvres."""
import argparse
import ctypes as c
import hashlib
import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
LEGS = ['fl', 'fr', 'rl', 'rr']
COMMANDS = {'stand': 4, 'forward': 1, 'left': 0, 'right': 2}


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


# Observe the actual Three.js meshes that View registers and marks visible.
# This observer records references only. It does not change the commands or poses.
OBSERVE = """
const writeMap = Map.prototype.set;
window.turnMeshes = {};
Map.prototype.set = function(k, v) {
    if (v?.isMesh && /^(chassis|(fl|fr|rl|rr)_roll)$/.test(k)) turnMeshes[k] = v;
    return writeMap.call(this, k, v);
};
"""
SAMPLE = """
(index) => {
  const timeline = document.getElementById('timeline');
  timeline.value=index;
  timeline.dispatchEvent(new Event('input'));
  const chassis = turnMeshes.chassis;
  return ['fl', 'fr', 'rl', 'rr'].map((leg,i) => {
    const mesh=turnMeshes[leg+'_roll'];
    if (!mesh.visible || mesh.parent!==chassis.parent) throw new Error('CAD shoulder is hidden or detached: '+leg);
    const q=chassis.quaternion.clone().invert().multiply(mesh.quaternion);
    const side=i%2 ? -1 : 1;
    const angle=2*Math.atan2(side*q.x,q.w);
    const display=document.querySelector('#shoulderMotion [data-leg="'+leg+'"]');
    return {angle:Math.atan2(Math.sin(angle),Math.cos(angle))*180/Math.PI,
            tilt:Math.hypot(q.y,q.z), text:display?.value};
  });
}
"""


def yaw(qpos):
    w, x, y, z = qpos[3:7]
    return math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def limits(series):
    return [round(min(series), 3), round(max(series), 3)]


def native_replay(folder):
    # The simulator's C ABI drives the same C++ gait/estimator called by the ESP32.
    # Replay emitted sensor samples into a freshly compiled host binary, including
    # the measured initial support pose and the actual 50 Hz commands.
    library = folder / 'turn-policy.so'
    subprocess.run(['c++', '-std=c++17', '-O2', '-fPIC', '-shared', '-DTERRAIN_ARM_IMU',
                    str(ROOT/'controller/policy.cpp'), '-o', str(library)], check=True)
    policy = c.CDLL(str(library))
    policy.armSeed.argtypes = [c.c_float,c.c_float,c.c_int]
    policy.measured.argtypes = [c.c_int,c.c_float]
    policy.target.argtypes = [c.c_int]
    policy.target.restype = c.c_float
    policy.sensors.argtypes = [c.c_float]*10+[c.c_int]+[c.c_float]*4+[c.c_int]
    results = {}
    for name in COMMANDS:
        record = json.loads((folder/(name+'.json')).read_bytes())
        assert record['config']['revision'] == 'bank-stop-v1'
        policy.reset()
        policy.armSeed(*record['config']['armPose'],2)
        errors = []
        for frame in record['frames']:
            if frame['time'] > 6.000001:
                break
            for j, angle in enumerate(frame['measured']):
                policy.measured(j,angle)
            cmd=frame['command']
            policy.sensors(*frame['raw'],cmd['forward'],cmd['side'],cmd['yaw'],cmd['hz'],int(cmd['adaptive']))
            assert policy.state() == frame['out']['state']
            errors.extend(abs(policy.target(j)-target) for j,target in enumerate(frame['out']['angles']))
        assert len(errors) == 301*12 and max(errors)<.003, (name,max(errors))
        results[name] = round(max(errors),7)
    return results


def measure(page, html, new, tmp):
    page.goto(html.as_uri() + '?course=flat')
    page.wait_for_selector('#play:enabled', timeout=45000)
    results = {}
    for name, button in COMMANDS.items():
        # Both releases go through the same physical Run and the same pad commands.
        page.locator('#pad button').nth(button).click()
        page.click('#trial')
        with page.expect_download() as capture:
            page.click('#save')
        filename = tmp / (name + '.json')
        capture.value.save_as(filename)
        trace = json.loads(filename.read_bytes())
        config = trace['config']
        assert config['mode'] == 'flat' and config['shoulder'] == 'printed' and config['seed'] == 42
        frames = [f for f in trace['frames'] if f['time'] <= 6.000001]
        assert len(frames) == 301 and abs(frames[-1]['time'] - 6) < .00001, (name, len(frames))
        period = frames[50:]   # start-up is included in yaw/displacement, excluded from cyclical spans
        rows = {}
        for leg, key in enumerate(LEGS):
            j = 3*leg
            rows[key] = {
                'target_deg': limits([f['out']['angles'][j] for f in period]),
                'encoder_deg': limits([f['measured'][j] for f in period]),
                'solver_deg': limits([math.degrees(f['qpos'][7+j]) for f in period]),
                'peak_nm': round(max(abs(f['effort'][j]) for f in period), 3),
            }
        render_error = 0
        readout_error = 0
        for i in range(50, 301, 10):
            actual = page.evaluate(SAMPLE, i)
            for j, sample in enumerate(actual):
                expected = math.degrees(frames[i]['qpos'][7+3*j])
                render_error = max(render_error, abs(sample['angle'] - expected))
                assert sample['tilt'] < 2e-6
                if new:
                    text = sample['text']
                    shown = float(text.replace(',', '.').removesuffix('°'))
                    readout_error = max(readout_error, abs(shown - expected))
        assert render_error < 1e-4 and readout_error < .051, (name, render_error, readout_error)
        first, last = frames[0]['qpos'], frames[-1]['qpos']
        bearing = yaw(last)-yaw(first)
        bearing = (bearing+180)%360-180
        results[name] = {
            'yaw_deg': round(bearing, 3),
            'dx_mm': round((last[0]-first[0])*1000, 2),
            'dy_mm': round((last[1]-first[1])*1000, 2),
            'min_body_z_mm': round(min(f['qpos'][2] for f in frames)*1000, 2),
            'shoulders': rows,
            'visible_cad_max_error_deg': round(render_error, 6),
            'trace_sha256': digest(json.dumps(frames, sort_keys=True, separators=(',', ':')).encode()),
        }
        if new:
            results[name]['display_max_error_deg'] = round(readout_error, 4)
        assert results[name]['min_body_z_mm'] > 130
        assert (name != 'left' or bearing > 55) and (name != 'right' or bearing < -55)
        if name in ('left','right'):
            assert all(v['encoder_deg'][1]-v['encoder_deg'][0] > 8 for v in rows.values())
        if name == 'forward':
            assert abs(bearing) < 5 and results[name]['dx_mm'] > 300
        page.click('#back')  # leave the timeline and restore live pad commands
        print(html.name, name, results[name]['yaw_deg'], flush=True)
    return results, config


def check_demo(page, html):
    page.goto(html.as_uri() + '?course=flat&demo=turn')
    page.wait_for_selector('#play:enabled', timeout=45000)
    assert page.is_checked('#showShoulderAngles')
    for attempt in range(2):
        if attempt:
            page.click('#turnShoulders')
        page.wait_for_function("""document.querySelector('#tm').textContent==='6,00 с' &&
                                  document.querySelector('#play').textContent==='Продолжить'""", timeout=90000)
        assert page.inner_text('#play') == 'Продолжить'
        heading = float(page.inner_text('#shoulderHeading').replace(',', '.').strip('°'))
        assert 55 < heading < 100 and page.locator('#pad button').first.get_attribute('aria-pressed') == 'true'
    page.click('#turnShoulders')
    page.locator('#pad button').nth(2).click()
    page.wait_for_function("parseFloat(document.querySelector('#tm').textContent.replace(',', '.'))>6.05", timeout=90000)
    assert page.inner_text('#play') == 'Пауза'


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--before', type=Path, help='HTML of the original release for a paired run')
    args = parser.parse_args()
    report_path = ROOT / 'checks/shoulder_turns.json'
    current = ROOT / 'Terrain_Lab.html'
    with TemporaryDirectory() as tmp, sync_playwright() as pw:
        shells = sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser = pw.chromium.launch(executable_path=shells[-1] if shells else None,
                                     args=['--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
        page = browser.new_page(offline=True)
        page.add_init_script(OBSERVE)
        errors = []
        page.on('pageerror', lambda e: errors.append(str(e)))
        if args.before:
            before, _ = measure(page, args.before.resolve(), False, Path(tmp))
            previous_html = digest(args.before.read_bytes())
        else:
            saved = json.loads(report_path.read_bytes())
            before, previous_html = saved['before'], saved['before_html_sha256']
        after, config = measure(page, current, True, Path(tmp))
        native_errors = native_replay(Path(tmp))
        for key in COMMANDS:
            assert before[key] == {k:v for k,v in after[key].items() if k != 'display_max_error_deg'}, key
        check_demo(page, current)
        assert not errors, errors
        browser.close()
    result = {'physical_trials':0, 'source':'matched MuJoCo simulations and native firmware replay',
              'model_config':config, 'before_html_sha256':previous_html,
              'after_html_sha256':digest(current.read_bytes()),
              'native_max_target_error_deg':native_errors,
              'sample_hz':50, 'duration_s':6, 'shoulder_window_s':[1,6],
              'cad_samples_per_leg_and_command':26, 'command_order':list(COMMANDS),
              'axes':'Left shoulders +X, right shoulders -X; yaw about +Z',
              'policy_sha256':digest((ROOT/'lab/arm-start.wasm').read_bytes()),
              'before':before, 'after':after}
    report_path.write_text(json.dumps(result, indent=2)+'\n')
    print('Four matched manoeuvres; visible CAD, servo observations, gait commands, turn demonstration and manual override passed.')
