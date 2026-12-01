"""Exercise the two packaged physics simulators, entirely offline, through their model tabs."""
from pathlib import Path
import sys

from playwright.sync_api import sync_playwright


ROOT = Path(__file__).resolve().parents[1]


def check_page(page, model):
    compact = model == 'compact'
    nav = page.get_by_role('navigation', name='Модель робособаки')
    page.locator('#play:enabled').wait_for(timeout=45000)
    assert nav.get_attribute('data-model') == model
    assert ('8 × FS90' if compact else '12 × ST3215') in nav.locator('[aria-current=page]').inner_text()
    assert nav.get_by_role('link').count() == 1
    width = page.viewport_size['width']
    for item in nav.locator(':scope > *').all():
        box = item.bounding_box()
        assert box and box['x'] >= 0 and box['x'] + box['width'] <= width + 1, box
    canvas = page.locator('#stage canvas')
    assert canvas.count() == 1 and canvas.evaluate('(c) => c.width > 0 && c.height > 0')
    if compact:
        assert page.url.endswith('/simulator/FS90_Lab.html#school')
        assert page.input_value('#drive') == 'school'
        assert page.inner_text('#simMass') == '188'
        table, clock, step = '#channels', '#timer', '#single'
    else:
        assert page.url.endswith('/terrain_lab/Terrain_Lab.html')
        page.select_option('#armStart', '')
        table, clock, step = '#joints', '#tm', '#step'
    page.locator(step).click()
    assert float(page.inner_text(clock).split()[0].replace(',', '.')) > 0
    assert page.locator(table + ' tr').count() == (8 if compact else 12)
    return nav.get_by_role('link')


def round_trip(page, start, model):
    other = 'terrain' if model == 'compact' else 'compact'
    page.goto(start)
    check_page(page, model).click()
    check_page(page, other).click()
    check_page(page, model)
    assert page.url == start


with sync_playwright() as p:
    cache = Path.home() / 'Library/Caches/ms-playwright'
    shells = sorted(cache.glob('chromium_headless_shell-*/**/chrome-headless-shell'))
    browser = p.chromium.launch(executable_path=shells[-1] if shells else None,
                                args=['--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    page = browser.new_page(offline=True, viewport={'width': 1280, 'height': 840})
    errors = []
    page.on('pageerror', lambda error: errors.append(str(error)))
    round_trip(page, (ROOT / 'simulator/FS90_Lab.html').as_uri() + '#school', 'compact')
    page.set_viewport_size({'width': 320, 'height': 760})
    round_trip(page, (ROOT / 'terrain_lab/Terrain_Lab.html').as_uri(), 'terrain')
    # Optionally repeat from an older on-disk path preserved with directory symlinks.
    if len(sys.argv) > 1:
        round_trip(page, Path(sys.argv[1]).absolute().as_uri(), 'terrain')
    assert not errors, errors
    browser.close()
print('Offline model switching passed with working 8- and 12-servo simulations at both viewport sizes.')
