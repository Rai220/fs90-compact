"""Run all eight launcher choices in headless Chromium. Pass the deployed launcher URL to test Pages."""
import json
import re
import sys
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from playwright.sync_api import expect, sync_playwright


ROOT = Path(__file__).resolve().parents[1]
COURSES = ('flat', 'home', 'yard', 'step')
HEIGHTS = {
    'compact': {'home': 15, 'yard': 5, 'step': 18},
    'terrain': {'home': 20, 'yard': 16, 'step': 18},
}
FS90_TRIAL = {'flat': 'flat', 'home': 'school_home15', 'yard': 'school_yard42'}


def verify_choice(page, name, value):
    expect(page.locator(f'input[name="{name}"]:checked')).to_have_value(value)


def verify_landing(page, url):
    page.goto(url)
    verify_choice(page, 'model', 'terrain')
    target = urlparse(page.locator('#launch').get_attribute('href'))
    assert target.path.endswith('terrain_lab/Terrain_Lab.html') and parse_qs(target.query)['course'] == ['flat']
    for model in ('terrain', 'compact'):
        details = page.locator('#bom-' + model)
        expect(details).to_be_visible()
        def rubles(text):
            assert '₽' in text
            return int(re.sub(r'[^0-9]', '', text))
        total = rubles(details.locator('tfoot td').inner_text())
        assert sum(rubles(s) for s in details.locator('tbody td').all_inner_texts()) == total
        budget_path = ('terrain_lab/' if model == 'terrain' else '') + 'BUDGET_RU.md'
        links = details.locator('a')
        expect(links).to_have_count(1)
        href = links.get_attribute('href')
        assert href in (budget_path, 'https://github.com/Rai220/fs90-compact/blob/main/' + budget_path)
        budget = (ROOT / budget_path).read_text()
        assert f'{total:,}'.replace(',', ' ') in ' '.join(budget.split())
        card = page.locator(f'label:has(input[name="model"][value="{model}"])')
        card.click()
        assert abs(rubles(card.locator('.option-price').inner_text()) - total) <= 50
        assert page.locator('#turn-demo-link').is_visible() == (model == 'terrain')


def verify_run(page, model, course, references):
    page.locator('#play:enabled').wait_for(timeout=60000)
    nav = page.get_by_role('navigation', name='Модель робособаки')
    expect(nav).to_have_attribute('data-model', model)
    target = urlparse(page.url)
    assert parse_qs(target.query).get('course') == [course], page.url
    canvas = page.locator('#stage canvas')
    expect(canvas).to_be_visible()
    assert canvas.evaluate('c => c.width > 0 && c.height > 0')
    follow = page.get_by_role('checkbox', name='Следить за собакой', exact=True)
    expect(follow).to_be_checked()
    follow.uncheck()

    compact = model == 'compact'
    height = HEIGHTS[model].get(course)
    if compact:
        assert target.path.endswith('/simulator/FS90_Lab.html') and target.fragment == 'school'
        expect(page.locator('#drive')).to_have_value('school')
        expect(page.locator('#simMass')).to_have_text('188')
        expect(page.locator('#cards [aria-pressed=true]')).to_have_attribute('data-mode', course)
        # Visibility here depends on the instantiated Run's route property.
        assert page.locator('#routeStatus').is_visible() == (course in ('home', 'yard'))
        table, step, clock, wrapper = '#channels tr', '#single', '#timer', '#levelwrap'
    else:
        assert target.path.endswith('/terrain_lab/Terrain_Lab.html')
        expect(page.locator('#mode')).to_have_value(course)
        table, step, clock, wrapper = '#joints tr', '#step', '#tm', '#levelWrap'

    if height is None:
        expect(page.locator(wrapper)).to_be_hidden()
    else:
        expect(page.locator('#level')).to_have_value(str(height))
    expect(page.locator(table)).to_have_count(8 if compact else 12)
    before = page.locator(clock).inner_text()
    page.locator(step).click()
    expect(page.locator(clock)).not_to_have_text(before)
    assert float(page.locator(clock).inner_text().split()[0].replace(',', '.')) > 0
    expect(follow).not_to_be_checked()
    follow.check()

    if compact:
        # Compare the actual body's travel to the existing deterministic solver runs.
        page.locator('#trial').click()
        distance = int(page.locator('#dist').inner_text())
        if course in FS90_TRIAL:
            assert distance == references[FS90_TRIAL[course]], (course, distance)
        else:
            # This particular 18 mm comparison is new. Repeat via the simulator's own controls.
            page.locator('[data-mode=step]').click()
            page.locator('#level').fill('18')
            page.locator('#level').dispatch_event('change')
            page.locator('#trial').click()
            assert distance == int(page.locator('#dist').inner_text()), (course, distance)
    else:
        # The trace exports the configuration and first sample from the running physics instance.
        with page.expect_download() as saved:
            page.locator('#save').click()
        trace = json.loads(saved.value.path().read_text())
        assert trace['source'] == 'simulation' and trace['frames']
        assert trace['config']['mode'] == course, trace['config']
        if height is not None:
            assert trace['config']['height'] == height, trace['config']


def check_keyboard(page, url):
    page.set_viewport_size({'width': 320, 'height': 740})
    page.goto(url)
    assert page.evaluate('document.documentElement.scrollWidth <= innerWidth')
    photos = page.locator('label img')
    expect(photos).to_have_count(2)
    assert photos.evaluate_all('imgs => imgs.every(img => img.complete && img.naturalWidth > 0)')
    for item in page.locator('label, #launch').all():
        box = item.bounding_box()
        assert box and box['width'] > 0 and 0 <= box['x'] < box['x'] + box['width'] <= 321, box
    for _ in range(10):
        page.keyboard.press('Tab')
        if page.locator('input[name=model]:focus').count():
            break
    expect(page.locator('input[name=model]:focus')).to_have_count(1)
    verify_choice(page, 'model', 'terrain')
    page.keyboard.press('ArrowRight')
    verify_choice(page, 'model', 'compact')
    page.keyboard.press('Tab')
    expect(page.locator('input[name=course]:focus')).to_have_count(1)
    page.keyboard.press('ArrowRight')
    verify_choice(page, 'course', 'home')
    page.keyboard.press('Tab')
    expect(page.locator('#launch')).to_be_focused()
    page.keyboard.press('Enter')
    page.locator('#play:enabled').wait_for(timeout=60000)
    expect(page.locator('#cards [aria-pressed=true]')).to_have_attribute('data-mode', 'home')


def main():
    url = sys.argv[1] if len(sys.argv) > 1 else (ROOT / 'index.html').as_uri()
    references = {r['id']: r['x_mm'] for r in json.loads((ROOT / 'checks/walk_loads.json').read_text())['trials']
                  if r['style'] == 'smooth' and r['profile'] == 'school'}
    cache = Path.home() / 'Library/Caches/ms-playwright'
    shells = sorted(cache.glob('chromium_headless_shell-*/**/chrome-headless-shell'), key=lambda f: f.stat().st_mtime)
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(executable_path=shells[-1] if shells else None,
                    args=['--use-angle=swiftshader', '--enable-unsafe-swiftshader'])
        page = browser.new_page(offline=urlparse(url).scheme == 'file', viewport={'width': 1280, 'height': 840})
        errors = []
        page.on('pageerror', lambda error: errors.append(str(error)))
        verify_landing(page, url)
        for model in HEIGHTS:
            for course in COURSES:
                page.goto(url)
                for group, value in [('model', model), ('course', course)]:
                    page.locator(f'label:has(input[name="{group}"][value="{value}"])').click()
                    verify_choice(page, group, value)
                page.locator('#launch').click()
                verify_run(page, model, course, references)
                print(f'Passed {model}/{course}', flush=True)
        page.get_by_role('link', name='Модели и трассы').click()
        verify_choice(page, 'model', 'terrain')
        verify_choice(page, 'course', 'step')
        check_keyboard(page, url)
        assert not errors, errors
        browser.close()
    print('Passed return link, mobile layout and keyboard-only launch.', flush=True)


if __name__ == '__main__':
    main()
