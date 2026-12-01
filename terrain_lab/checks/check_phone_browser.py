"""Exercise the actual ESP32 page offline against its C++ lease and the 3D model."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

def main():
    with sync_playwright() as pw, TemporaryDirectory() as tmp:
        bins=sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
        browser=pw.chromium.launch(executable_path=bins[-1] if bins else None,args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
        p=browser.new_page(offline=True,viewport={'width':1280,'height':820})
        p.set_default_timeout(20000)
        errors=[];p.on('pageerror',lambda exc:errors.append(str(exc)))
        p.goto((ROOT/'Terrain_Lab.html').as_uri())
        el=lambda k:p.locator('#'+k)
        p.wait_for_selector('#play:enabled')
        el('phonePanel').locator('summary').click()
        phone=p.frame_locator('#phoneSlot iframe')
        arm=phone.locator('#arm')
        arm.wait_for()
        phone.locator('#gait').select_option('2')
        arm.click()
        phone.locator('#stand:enabled').wait_for()
        assert el('adaptive').input_value()=='edge' and el('hz').input_value()=='0'
        # Use real pointer events so cancellation and capture run in the shipped page.
        def hold(action,ms):
            b=phone.locator(f'[data-action="{action}"]')
            b.scroll_into_view_if_needed();box=b.bounding_box()
            p.mouse.move(box['x']+box['width']/2,box['y']+box['height']/2);p.mouse.down()
            p.wait_for_function('a=>window.terrainPhoneLab.state().direction===a',arg=action)
            p.wait_for_timeout(ms)
        for action in [4,8,6]:
            hold(action,500)
            p.mouse.up()
            p.wait_for_function('window.terrainPhoneLab.state().direction===3')
        hold(4,350)
        phone.locator('#testLoss').evaluate('b=>b.click()')
        p.wait_for_function("document.querySelector('#phoneResult').textContent.includes('0,35')")
        p.wait_for_function("document.querySelector('#phoneResult').textContent.includes('1,2')")
        p.mouse.up()
        arm.wait_for(state='visible')
        phone.locator('#arm:enabled').wait_for()
        assert phone.locator('#mode').inner_text()=='Приводы выключены'
        when=el('tm').inner_text();p.wait_for_timeout(300);assert el('tm').inner_text()==when
        with p.expect_download() as dl:el('save').click()
        path=Path(tmp)/'radio.json';dl.value.save_as(path);record=json.loads(path.read_bytes())
        c=[f['command'] for f in record['frames']]
        assert record['source']=='simulation' and record['config']['revision']=='edge-swing-v1'
        assert all(any(f[k]==1 for f in c) for k in ('forward','side','yaw'))
        assert all(c[-1][k]==0 for k in ('forward','side','yaw'))
        assert len(c)>50 and max(f['qpos'][0] for f in record['frames'])-min(f['qpos'][0] for f in record['frames'])>.005
        assert any(abs(end-start)>1 for start,end in zip(record['frames'][0]['measured'],record['frames'][-1]['measured']))
        phone.locator('#gait').select_option('11');arm.click();phone.locator('#stand:enabled').wait_for()
        assert el('adaptive').input_value()=='crawl' and el('crawlFootfall').is_visible()
        hold(9,500);p.mouse.up();phone.locator('#off').click()
        phone.locator('#arm:enabled').wait_for()
        p.set_viewport_size({'width':390,'height':800})
        assert p.evaluate('document.documentElement.scrollWidth<=innerWidth+1')
        assert phone.locator('body').evaluate('e=>e.scrollWidth<=innerWidth+1')
        el('phonePanel').locator('summary').click()
        p.wait_for_function('!window.terrainPhoneLab')
        assert not errors,errors
        print(len(c),'physics frames, 3 command axes, stand, disconnect and deliberate re-arm passed',flush=True)
        browser.close()
if __name__=='__main__':main()
