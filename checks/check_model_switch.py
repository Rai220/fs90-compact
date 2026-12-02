"""Exercise the two packaged physics simulators, entirely offline, through their model tabs."""
from pathlib import Path
import sys
from urllib.parse import parse_qs, urlsplit

from playwright.sync_api import sync_playwright


ROOT = Path(__file__).resolve().parents[1]


def check_page(page, model, course):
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
    url = urlsplit(page.url)
    if compact:
        assert url.path.endswith('/simulator/FS90_Lab.html') and url.fragment == 'adaptive'
        assert page.input_value('#drive') == 'front'
        assert page.inner_text('#simMass') == '196'
        assert page.locator('[data-mode][aria-pressed=true]').get_attribute('data-mode') == course
        table, clock, step = '#channels', '#timer', '#single'
    else:
        assert url.path.endswith('/terrain_lab/Terrain_Lab.html')
        assert page.input_value('#mode') == course
        table, clock, step = '#joints', '#tm', '#step'
    height = {'step': 18, 'home': 15 if compact else 20, 'yard': 5 if compact else 16}.get(course)
    if height is not None:
        assert int(page.input_value('#level')) == height
    home = page.get_by_role('link', name='Модели и трассы')
    assert parse_qs(urlsplit(home.get_attribute('href')).query) == {'model': [model], 'course': [course]}
    page.locator(step).click()
    assert float(page.inner_text(clock).split()[0].replace(',', '.')) > 0
    assert page.locator(table + ' tr').count() == (8 if compact else 12)
    return nav.get_by_role('link')


def round_trip(page, start, model, course):
    other = 'terrain' if model == 'compact' else 'compact'
    page.goto(start)
    check_page(page, model, course).click()
    check_page(page, other, course).click()
    check_page(page, model, course)
    assert urlsplit(page.url).path == urlsplit(start).path
    assert parse_qs(urlsplit(page.url).query) == {'course': [course]}
    page.get_by_role('link', name='Модели и трассы').click()
    assert urlsplit(page.url).path.endswith('/index.html')
    assert parse_qs(urlsplit(page.url).query) == {'model': [model], 'course': [course]}
    assert page.locator('[name=model]:checked').input_value() == model
    assert page.locator('[name=course]:checked').input_value() == course


with sync_playwright() as p:
    cache = Path.home() / 'Library/Caches/ms-playwright'
    shells = sorted(cache.glob('chromium_headless_shell-*/**/chrome-headless-shell'))
    browser = p.chromium.launch(executable_path=shells[-1] if shells else None,
                                args=['--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
    page = browser.new_page(offline=True, viewport={'width': 1280, 'height': 840})
    errors = []
    page.on('pageerror', lambda error: errors.append(str(error)))
    compact = (ROOT / 'simulator/FS90_Lab.html').as_uri()
    terrain = (ROOT / 'terrain_lab/Terrain_Lab.html').as_uri()
    round_trip(page, compact + '?course=flat#adaptive', 'compact', 'flat')
    round_trip(page, terrain + '?course=yard', 'terrain', 'yard')
    page.set_viewport_size({'width': 320, 'height': 760})
    round_trip(page, terrain, 'terrain', 'home')
    round_trip(page, compact + '?course=step#adaptive', 'compact', 'step')
    page.goto(compact + '?course=step#school')
    page.locator('#play:enabled').wait_for()
    page.locator('#trial').click()
    assert 'Переход четырьмя лапами пока не подтверждён' in page.inner_text('#stepStatus')
    # Manual course changes must supersede the original link selection.
    page.locator('[data-mode=yard]').click()
    page.locator('.model-switch a').click()
    check_page(page, 'terrain', 'yard')
    page.select_option('#mode', 'incline')
    assert 'course=' not in page.locator('.model-switch a').get_attribute('href')
    assert 'course=' not in page.locator('#courseHome').get_attribute('href')
    # Optionally repeat from an older on-disk path preserved with directory symlinks.
    if len(sys.argv) > 1:
        round_trip(page, Path(sys.argv[1]).absolute().as_uri(), 'terrain', 'home')
    assert not errors, errors
    browser.close()
print('Offline model switching passed with working 8- and 12-servo simulations at both viewport sizes.')
