// Run after the combined Pages build, with the same Playwright setup as tests/site.browser.mjs.
import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { preview } from 'vite';
import { physics, inverse } from '../src/lessons.js';
import { lessons as aba } from '../../aba/src/tutorial.js';

const { chromium } = await import(process.env.PLAYWRIGHT_MODULE || 'playwright');
const browser = await chromium.launch({
  executablePath: process.env.CHROME_EXECUTABLE || (existsSync('/usr/bin/google-chrome') ? '/usr/bin/google-chrome' : undefined),
  args: ['--no-sandbox', '--enable-unsafe-swiftshader'],
});
const base = '/GTDynamics/';
const server = await preview({
  root: fileURLToPath(new URL('../../', import.meta.url)), configFile: false, base,
  preview: { host: '127.0.0.1', port: 0, strictPort: true },
});
try {
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } });
  page.setDefaultTimeout(10000);
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  page.on('response', r => { if (r.status() >= 400 && !r.url().endsWith('favicon.ico')) errors.push(r.url()); });
  const url = 'http://127.0.0.1:' + server.httpServer.address().port + base;
  await page.goto(url + '#arm-physics');
  const app = page.frameLocator('iframe');
  await app.locator('.scene[data-ready=true][data-geometry=procedural]').waitFor();
  assert(await app.locator('footer').evaluate(node => node.getBoundingClientRect().bottom <= innerHeight));
  const time = app.getByRole('slider', { name: 'Motion time' });
  await app.getByLabel('Play motion', { exact: true }).click();
  await app.locator('main:not([data-frame="0"])').waitFor();
  await app.getByLabel('Pause motion', { exact: true }).click();
  await time.fill('70');
  let steps = physics.steps;
  async function visitLessons() {
    const constraints = app.locator('.graph-picker .constraint');
    assert.equal(await constraints.count(), 6);
    for (const constraint of await constraints.all()) {
      // MathJax represents the equality sign by its Unicode code point.
      assert.equal(await constraint.locator('path[data-c="3D"]').count(), 1);
    }
    for (let i = 0; i < steps.length; i++) {
      await app.getByLabel('Jump to step').selectOption(String(i));
      assert.equal(await app.locator('.lesson h2').textContent(), steps[i].title);
      await app.locator('.lesson .equation svg').waitFor();
      if (steps === physics.steps) {
        const cue = app.locator('.lesson-factor');
        if (steps[i].phase) {
          assert.equal(await cue.count(), 0);
        } else {
          const square = app.locator('.graph-side .factor-node.lit');
          assert.equal(await cue.locator('strong').innerText(), await square.locator('text').textContent());
          const label = await square.getAttribute('aria-label');
          assert((await cue.innerText()).toLowerCase().endsWith(label.toLowerCase()));
        }
      }
      if (steps[i].phase) continue;
      await app.getByRole('button', { name: 'GTDynamics factors' }).click();
      assert(await app.locator('.lesson .factor svg').isVisible());
      assert(await app.locator('.lesson .constraint svg').isVisible());
      assert.equal(await app.locator('.lesson .values tbody tr').count(), 3);
      await app.getByRole('button', { name: 'Theory', exact: true }).click();
      assert.equal(await time.inputValue(), '70');
    }
  }
  await visitLessons();
  const jump = phase => app.getByLabel('Jump to step').selectOption(String(steps.findIndex(s => s.phase === phase)));
  const graph = app.locator('.graph-side');
  const outputs = app.locator('.torques output');
  await jump('physics');
  assert.equal(await graph.locator('.factor-node').count(), 18);
  async function switchTo(appName, tutorial) {
    await app.locator('.tutorials').getByText(appName, { exact: true }).click();
    await app.locator('.tutorials [aria-current=page]').filter({ hasText: appName }).waitFor();
    await app.locator('.scene[data-ready=true]').waitFor();
    steps = tutorial.steps;
    await time.fill('70');
    await visitLessons();
    await jump('known');
    assert.equal(await graph.locator('.known').count(), 15);
    assert.equal(await graph.locator('.root').count(), 3);
  }
  await switchTo('RNEA', inverse);
  await jump('conditioned');
  assert.match(await graph.locator('.graph-head').innerText(), /Linear constraints/);
  assert.match(await app.locator('.lesson-body p').innerText(), /63 linear equations for 63 unknowns/);
  const matrix = app.locator('.matrix');
  await matrix.locator('svg').waitFor();
  const below = async () => Number(await matrix.locator('svg').getAttribute('data-below'));
  assert.equal(await matrix.locator('.block').count(), 30);
  assert.equal(await matrix.locator('.pivot').count(), 13);
  assert(await below() > 0);
  await matrix.getByRole('button', {name: 'RNEA', exact: true}).click();
  assert.equal(await below(), 0);
  await matrix.getByRole('button', {name: 'Original'}).click();
  assert(await below() > 0);
  const tile = matrix.getByRole('button', {name: 'WrenchFactor 2 × F₂'});
  await tile.hover();
  assert.equal(await graph.locator('.balance.lit').count(), 1);
  await tile.click();
  assert.equal(await matrix.locator('dialog[open] tbody tr').count(), 6);
  await matrix.getByLabel('Close coefficients').click();
  await app.getByRole('button', {name: 'Robot', exact: true}).click();
  assert.equal(await matrix.count(), 0);
  await app.getByRole('button', {name: 'Matrix', exact: true}).click();
  assert.equal(await graph.locator('.factor-node').count(), 13);
  await app.locator('footer .next').click();
  await app.getByRole('button', { name: '▶ Play steps' }).click();
  await graph.locator('.assignment').first().waitFor({state: 'attached'});
  await app.getByRole('button', { name: 'Pause', exact: true }).click();
  await app.getByRole('button', { name: 'Reset', exact: true }).click();
  for (let n = 1; n <= 13; n++) {
    await app.locator('footer .next').click();
    assert.equal(await graph.locator('.factor-node').count(), 13 - n);
    const rule = await app.locator('.assignment-name strong').innerText();
    assert.match(rule, / → /);
    if (n === 2) assert.equal(rule, 'F₂ → τ₂');
    if (n === 13) assert.equal(rule, '0 → A₀');
    assert.equal(await matrix.locator('.block.active.pivot').count(), 1);
    if (n === 13) assert.equal(await below(), 0);
    assert.equal(await graph.locator('.assignment').count(), n);
    assert.deepEqual(await outputs.allTextContents(), ['—','—','—']);
  }
  await app.locator('footer .next').click();
  assert.equal(await graph.locator('.assignment path').count(), 17);
  assert.match(await app.locator('.dag-note').innerText(), /0 evaluated/);
  const node = label => graph.getByRole('button', {name: 'Parents of ' + label, exact: true});
  const parentLabels = async () => (await graph.locator('g.parent text').allTextContents()).sort();
  await node('F₂').click();
  await node('τ₂').hover();
  assert.deepEqual(await parentLabels(), ['A₂', 'R₃']);
  assert.equal(await graph.locator('.assignment path.traced').count(), 2);
  assert.equal(await matrix.locator('.block.active.pivot').getAttribute('aria-label'), 'WrenchFactor 2 × F₂');
  await node('τ₂').click();
  assert.deepEqual(await parentLabels(), ['F₂']);
  await node('τ₂').click();
  assert.deepEqual(await parentLabels(), []);
  await app.locator('footer .next').click();
  for (let n = 1; n <= 13; n++) {
    await app.locator('.order button').nth(n-1).click();
    assert.equal(await graph.locator('.evaluated').count(), n);
    assert.equal(await matrix.locator('.block.done.pivot').count(), n);
    assert.equal((await outputs.allTextContents()).filter(t => t !== '—').length, Math.max(0, n-10));
  }
  const before = await outputs.allTextContents();
  await app.getByLabel('Input q̈₂').fill('5');
  assert.notDeepEqual(await outputs.allTextContents(), before);
  await app.getByRole('button', { name: 'Restore', exact: true }).click();
  assert.deepEqual(await outputs.allTextContents(), before);
  await app.getByLabel('30 N load').check();
  const after = await outputs.allTextContents();
  assert.notEqual(before[1], after[1]);
  assert.equal(before[2], after[2]);
  await app.locator('footer .next').click();
  assert.deepEqual(await app.locator('.values tbody td:first-of-type').allTextContents(), after);
  assert.match(await app.locator('.values thead').innerText(), /Direct QR/);
  const errorsNm = await app.locator('.values tbody td:last-child').allTextContents();
  assert.equal(errorsNm.length, 3);
  assert(errorsNm.every(v => Number(v) < 1e-9));
  for (const gravity of [false, true]) {
    for (const loaded of [false, true]) {
      await app.getByLabel('Gravity').setChecked(gravity);
      await app.getByLabel('30 N load').setChecked(loaded);
      const maxError = parseFloat(await app.locator('.max-error').innerText());
      assert(maxError < 1e-9, 'Max browser torque difference ' + maxError);
      console.log({ gravity, loaded, maxError });
    }
  }
  await app.getByRole('button', { name: 'All 31 factors' }).click();
  assert.equal(await app.locator('.full-graph .factor-node').count(), 31);
  await app.locator('.full-graph .balance').nth(1).click();
  assert.match(await app.locator('.lesson h2').textContent(), /WrenchFactor · Link 2/);
  assert.equal(await app.locator('.lesson .factor circle').count(), 6);
  await app.getByLabel('30 N load').check();
  await app.getByLabel('Gravity').uncheck();
  await app.getByText('See the C++ graph', { exact: false }).click();
  await app.locator('details[open] pre').waitFor();
  await switchTo('ABA', aba);
  await jump('conditioned');
  await matrix.locator('svg').waitFor();
  assert.equal(await matrix.locator('.block.root').count(), 3);
  assert.equal(await matrix.locator('.pivot').count(), 10);
  await jump('build');
  for (let n = 1; n <= 13; ++n) {
    await app.locator('.order button').nth(n-1).click();
    assert.equal(await graph.locator('.assignment').count(), n);
    assert.equal(await graph.locator('.factor-node').count(), 13-n);
    assert.equal(await graph.locator('.root').count(), 3);
    assert.deepEqual(await outputs.allTextContents(), ['—','—','—']);
    if (n === 2) assert.equal(await matrix.locator('.pivot').count(), 11);
    if (n === 3) assert.match(await app.locator('.assignment-name strong').innerText(), /τ₃.*→ q̈₃/);
  }
  await jump('ready');
  assert.equal(await below(), 0);
  assert.equal(await matrix.locator('.pivot').count(), 13);
  assert(await graph.locator('.command').count() > 3);
  assert.match(await app.locator('.dag-note').innerText(), /0 evaluated/);
  assert.equal(await graph.locator('g.skipped').count(), 6);
  assert.equal(await matrix.locator('.pivot.skipped').count(), 6);
  await node('q̈₂').click();
  assert.deepEqual(await parentLabels(), ['A₁', 'τ₂', 'τ₃']);
  assert.equal(await graph.locator('.assignment path.traced.command').count(), 2);
  await node('A₀').press('Enter');
  assert.deepEqual(await parentLabels(), []);
  assert.match(await graph.locator('.factor-name').innerText(), /Fixed base · No parents/);
  await node('A₀').press('Escape');
  assert.equal(await graph.locator('.current').count(), 0);
  await jump('run');
  assert.equal(await app.locator('.order button').count(), 7);
  for (let n = 1; n <= 7; ++n) {
    await app.locator('.order button').nth(n-1).click();
    assert.equal(await graph.locator('.evaluated').count(), n);
    assert.equal((await outputs.allTextContents()).filter(t => t !== '—').length, Math.floor(n/2));
  }
  const driven = await outputs.allTextContents();
  await node('τ₃').hover();
  assert.deepEqual(await parentLabels(), []);
  assert.equal(await graph.locator('.assignment path.traced').count(), 0);
  assert.match(await graph.locator('.factor-name').innerText(), /Input · No parents/);
  await app.getByLabel('Input τ₃').fill('1.25');
  assert.notDeepEqual(await outputs.allTextContents(), driven);
  await app.getByLabel('Drive').uncheck();
  assert.equal(await app.getByLabel('Input τ₃').inputValue(), '0');
  assert.notDeepEqual(await outputs.allTextContents(), driven);
  assert.equal(await graph.locator('.evaluated').count(), 7);
  assert.equal(await graph.locator('.skipped.evaluated').count(), 0);
  assert.match(await graph.locator('.factor-name').innerText(), /7 \/ 7 evaluated/);
  await app.locator('footer .next').click();
  assert.equal(await graph.locator('.evaluated').count(), 7);
  assert.equal(await matrix.locator('.pivot.done').count(), 7);
  for (const drive of [false,true]) for (const gravity of [false,true]) for (const load of [false,true]) {
    await app.getByLabel('Drive').setChecked(drive);
    await app.getByLabel('Gravity').setChecked(gravity);
    await app.getByLabel('30 N load').setChecked(load);
    assert(parseFloat(await app.locator('.max-error').innerText()) < 1e-9);
  }
  await page.setViewportSize({ width: 390, height: 844 });
  assert(await app.locator('main').evaluate(() => document.documentElement.scrollWidth <= innerWidth + 1));
  await page.goto(url + 'rnea/#s20');
  await page.locator('.scene[data-ready=true]').waitFor();
  assert.equal(await page.locator('.lesson h2').textContent(), inverse.steps[3].title);
  assert.equal(await page.locator('.matrix svg').getAttribute('data-below'), '0');
  assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth + 1));
  await page.keyboard.press('ArrowRight');
  assert.equal(new URL(page.url()).hash, '#s5');
  await page.keyboard.press('Home');
  assert.equal(new URL(page.url()).hash, '#s1');
  assert.deepEqual(errors, []);
  console.log('PASS Arm Physics, RNEA and ABA under the site prefix, 35 lessons, conditioning, elimination, DAG playback, direct QR and sparse matrix, graph selection and mobile');
} finally {
  await browser.close();
  server.httpServer.closeAllConnections();
  await server.close();
}
