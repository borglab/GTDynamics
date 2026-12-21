// Run after the combined Pages build, with the same Playwright setup as tests/site.browser.mjs.
import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { preview } from 'vite';
import { steps } from '../src/lessons.js';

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
  await page.goto(url + '#rnea');
  const app = page.frameLocator('iframe');
  await app.locator('.scene[data-ready=true][data-geometry=procedural]').waitFor();
  assert(await app.locator('footer').evaluate(node => node.getBoundingClientRect().bottom <= innerHeight));
  const time = app.getByRole('slider', { name: 'Motion time' });
  await app.getByLabel('Play motion', { exact: true }).click();
  await app.locator('main:not([data-frame="0"])').waitFor();
  await app.getByLabel('Pause motion', { exact: true }).click();
  await time.fill('70');
  for (let i = 0; i < steps.length; i++) {
    await app.getByLabel('Jump to step').selectOption(String(i));
    assert.equal(await app.locator('.lesson h2').textContent(), steps[i].title);
    await app.locator('.lesson .equation svg').waitFor();
    await app.getByRole('button', { name: 'GTDynamics factors' }).click();
    assert(await app.locator('.lesson .factor svg').isVisible());
    assert.equal(await app.locator('.lesson .values tbody tr').count(), 3);
    await app.getByRole('button', { name: 'Theory', exact: true }).click();
    assert.equal(await time.inputValue(), '70');
  }
  await app.getByRole('button', { name: 'All 31 factors' }).click();
  assert.equal(await app.locator('.full .factor-node').count(), 31);
  await app.locator('.full .balance').nth(1).click();
  assert.match(await app.locator('.lesson h2').textContent(), /WrenchFactor · Link 2/);
  assert.equal(await app.locator('.lesson .factor circle').count(), 6);
  await app.getByLabel('30 N load').check();
  await app.getByLabel('Gravity').uncheck();
  await app.getByText('See the C++ graph', { exact: false }).click();
  await app.locator('details[open] pre').waitFor();
  await page.setViewportSize({ width: 390, height: 844 });
  assert(await app.locator('main').evaluate(() => document.documentElement.scrollWidth <= innerWidth + 1));
  await page.goto(url + 'rnea/#s20');
  await page.locator('.scene[data-ready=true]').waitFor();
  assert.equal(await page.locator('.lesson h2').textContent(), steps[19].title);
  await page.keyboard.press('ArrowRight');
  assert.equal(new URL(page.url()).hash, '#s21');
  await page.keyboard.press('Home');
  assert.equal(new URL(page.url()).hash, '#s1');
  assert.deepEqual(errors, []);
  console.log('PASS RNEA virtual site prefix, 26 lessons, playback, native comparison, graph selection and mobile');
} finally {
  await browser.close();
  server.httpServer.closeAllConnections();
  await server.close();
}
