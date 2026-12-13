// With Playwright and Edge installed, run against a fresh local studio:
// STUDIO_URL=http://127.0.0.1:PORT/ node --test tests/drive_focus.test.mjs
import assert from 'node:assert/strict';
import test from 'node:test';
import {chromium} from 'playwright';

test('compare select owns keyboard focus and interrupts driving', async t => {
  const url = process.env.STUDIO_URL;
  assert.match(url, /^http:\/\/127\.0\.0\.1:\d+\/$/);
  const browser = await chromium.launch({channel:'msedge', args:['--disable-background-networking','--disable-sync']});
  t.after(() => browser.close());
  const page = await browser.newPage({viewport:{width:1512,height:982}});
  await page.route('**/*', r => r.request().url().startsWith(url) ? r.continue() : r.abort());
  page.setDefaultTimeout(5000);
  await page.goto(url);
  await page.locator('.drv').waitFor();
  await page.locator('[data-view=compare]').click();
  const source = page.locator('#compare #source');
  t.diagnostic('Edge ' + browser.version());
  await page.evaluate(() => {
    window.focusTrace = [];
    for (const type of ['focusin','keydown','keyup']) {
      window.addEventListener(type, e => {
        if (e.composedPath()[0].id === 'source')
          window.focusTrace.push([type, e.target.id, e.key, e.defaultPrevented]);
      });
    }
  });
  const key = page.keyboard;
  const read = () => page.locator('#readings .metric b').evaluateAll(nodes => {
    const [x,y,yaw,vx,vy,wz,time,steps] = nodes.map(n => Number(n.textContent));
    return {x,y,yaw,vx,vy,wz,time,steps};
  });
  const moving = () => page.waitForFunction(() =>
    Number(document.querySelectorAll('#readings .metric b')[3].textContent) > 0);
  await source.focus();
  assert.ok(await source.evaluate(el => el.matches(':focus') && !el.matches(':open')));
  const initial = await read();
  await key.down('w');
  await page.waitForTimeout(420);
  await key.up('w');
  await page.waitForTimeout(180);
  const after = await read();
  const trace = await page.evaluate(() => window.focusTrace);
  t.diagnostic(JSON.stringify({initial,after,trace}));
  assert.deepEqual(after, initial);
  assert.ok(trace.some(([type,host,key,blocked]) =>
    type === 'keydown' && host === 'compare' && key === 'w' && !blocked));
  assert.equal(await page.locator('.drv .clock').textContent(), '0.00 s');
  // Use native select type-ahead without opening a platform popup.
  await page.waitForTimeout(1100);
  const session = await page.context().newCDPSession(page);
  await session.send('Input.dispatchKeyEvent', {type:'char', text:'直', key:'直'});
  assert.equal(await source.inputValue(), 'straight');
  assert.deepEqual(await read(), initial);

  await source.blur();
  await key.down('w');
  await moving();
  await source.focus();
  await page.waitForFunction(() => document.querySelector('.drv .badge').textContent === '已暂停');
  await page.waitForTimeout(180);
  const stopped = await read();
  assert.equal(stopped.vx, 0);
  await key.up('w');
  await page.waitForTimeout(180);
  assert.deepEqual(await read(), stopped);

  await source.blur();
  await key.down('w');
  await moving();
  await key.up('w');
  await page.waitForFunction(() => Number(document.querySelectorAll('#readings .metric b')[3].textContent) === 0);
  const released = await read();
  t.diagnostic(JSON.stringify({stopped,released,trace:await page.evaluate(() => window.focusTrace)}));
  assert.ok(released.x > stopped.x);
  assert.equal(released.vx, 0);
});
