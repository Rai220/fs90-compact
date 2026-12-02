"""Exercise the compact robot's live controls through the downloadable page or GitHub Pages."""
import sys
from pathlib import Path
from playwright.sync_api import expect, sync_playwright

root = Path(__file__).resolve().parents[1]
url = sys.argv[1] if len(sys.argv) > 1 else (root / 'simulator/FS90_Lab.html').as_uri()
with sync_playwright() as p:
    shells = sorted((Path.home()/'Library/Caches/ms-playwright').glob('chromium_headless_shell-*/**/chrome-headless-shell'))
    browser = p.chromium.launch(executable_path=shells[-1] if shells else None,
                                args=['--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    page = browser.new_page(offline=url.startswith('file:'), viewport={'width': 940, 'height': 800})
    errors = []
    page.on('pageerror', lambda err: errors.append(str(err)))
    page.goto(url + '?course=flat#adaptive')
    page.locator('#play:enabled').wait_for(timeout=60000)
    expect(page.locator('#drive')).to_have_value('front')
    expect(page.locator('#walkShape')).to_have_value('terrain')
    expect(page.locator('#speedCurve')).to_be_checked()
    expect(page.locator('#speedCurve')).to_be_disabled()
    expect(page.locator('#actionPanel')).to_be_visible()
    step = """n => { const step=document.getElementById('single');
                      for(let i=0;i<n;i++)step.click(); }"""
    for name in ('crouch', 'paw', 'bow', 'run'):
        btn = page.locator(f'[data-action="{name}"]')
        before = page.locator('#timer').inner_text()
        btn.click()
        expect(btn).to_have_attribute('aria-pressed', 'true')
        page.evaluate(step, 30)
        expect(page.locator('#timer')).not_to_have_text(before)
        for hip in ('senseLeft', 'senseRight'):
            assert '°' in page.locator('#' + hip).inner_text()
        page.evaluate(step, 230)
        expect(page.locator('#pilotState')).to_have_text('Стойка')
        expect(btn).to_be_enabled()
        expect(page.locator('.livecell')).to_have_count(8)
    assert int(page.locator('#dist').inner_text()) > 150
    # Interrupt a bow while holding the same physical robot position.
    page.locator('[data-action=bow]').click()
    page.evaluate(step, 40)
    before = page.locator('#timer').inner_text()
    page.locator('.motionpad [data-motion="0"]').click()
    expect(page.locator('#pilotState')).to_have_text('Возврат в стойку')
    page.evaluate(step, 45)
    expect(page.locator('#pilotState')).to_have_text('Стойка')
    assert page.locator('#timer').inner_text() != before
    page.locator('#stage').focus()
    page.keyboard.down('w')
    expect(page.locator('#commandName')).to_have_text('Вперёд')
    page.keyboard.up('w')
    expect(page.locator('#direction')).to_have_value('0')
    page.set_viewport_size({'width': 360, 'height': 740})
    for button in page.locator('[data-action]').all():
        box = button.bounding_box()
        assert box and 0 <= box['x'] < box['x'] + box['width'] <= 361, box
    page.select_option('#drive', 'school')
    expect(page.locator('#actionPanel')).to_be_hidden()
    expect(page.locator('#walkShape option[value=terrain]')).to_be_disabled()
    assert not errors, errors
    browser.close()
print('Four compact actions, neutral return, interruption, handheld layout and manual control passed.')
