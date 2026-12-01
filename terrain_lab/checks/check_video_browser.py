"""Validate the real offline page, both trace transports, identity and data-loss handling."""
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]
checks=ROOT/'checks'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    math_checks=json.loads(subprocess.check_output(['node',str(checks/'check_video_math.mjs')]))
    with sync_playwright() as pw,TemporaryDirectory() as tmp:
        shells=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        b=pw.chromium.launch(executable_path=shells[-1] if shells else None,
            args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        pg=b.new_page(offline=True,viewport={'width':1240,'height':820});pg.set_default_timeout(60000)
        errors=[];pg.on('pageerror',lambda e:errors.append(str(e)))
        el=lambda k:pg.locator('#'+k)
        pg.goto((ROOT/'Terrain_Lab.html').as_uri());pg.locator('#play:enabled').wait_for()
        el('videoPanel').locator('summary').click();el('videoDemo').click()
        assert 'Синтетическое видео' in el('videoInfo').inner_text()
        info=el('videoInfo').inner_text()
        assert el('videoPlot').is_visible() and el('videoPlot').locator('polyline').count()>=5
        el('videoPeak').click();assert int(el('timeline').input_value())>0 and 'по X / Y' in el('videoRead').inner_text()
        pg.evaluate("timeline.value=200;timeline.dispatchEvent(new Event('input'))")
        assert 'общего измерения нет' in el('videoRead').inner_text()
        el('file').set_input_files(checks/'video_example_trace.json')
        pg.wait_for_function("!videoInfo.textContent");el('videoFile').set_input_files(checks/'video_example.json')
        pg.wait_for_function("videoInfo.textContent.includes('Общее время')")
        assert info.endswith(el('videoInfo').inner_text())
        for filename in ['phone_example.json','traverse_example.json']:
            el('file').set_input_files(checks/filename)
            pg.wait_for_function("!videoInfo.textContent")
            el('videoFile').set_input_files(checks/'video_example.json')
            pg.wait_for_function("videoInfo.textContent.includes('другому журналу')")
            assert el('videoPlot').locator('polyline').count()==0
            # Use a deliberately synthetic stationary external measurement for the transport exercise.
            sample=json.loads((checks/'video_example.json').read_bytes())
            sample.update(trace_sha256=sha(checks/filename),robot_anchor_s=0.,video_anchor_s=0.,
                          samples=[[i/25,[0,0,0]] for i in range(26)])
            sample_path=Path(tmp)/'external.json';sample_path.write_text(json.dumps(sample))
            el('videoFile').set_input_files(sample_path)
            pg.wait_for_function("videoInfo.textContent.includes('Общее время')")
            if filename=='phone_example.json':
                assert 'Бортовая оптика недоступна' in el('videoInfo').inner_text()
                assert el('videoPlot').locator('polyline').count()==1 and el('videoPeak').is_disabled()
            else:
                assert el('videoPlot').locator('polyline').count()>=2
        el('back').click();assert el('videoPeak').is_disabled() and not el('videoInfo').inner_text()
        pg.set_viewport_size({'width':390,'height':840});assert pg.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert not errors,errors
        b.close()
    files=['Terrain_Lab.html','lab/src/app.mjs','lab/src/page.html','lab/src/video-panel.mjs','controller/include/Estimator.h',
           'checks/video_example.json','checks/video_example_trace.json','checks/check_video_math.mjs','checks/check_video_browser.py']
    report=dict(physical_tests=0,transports=['usb','wifi'],rejected_wrong_run=True,synthetic_math=math_checks,demo=info,
                hashes={p:sha(ROOT/p) for p in files})
    (checks/'video_browser.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(info,flush=True)


if __name__=='__main__':main()
