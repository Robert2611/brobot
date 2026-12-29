// Test of web/index.html in a browser with a simulated robot.
// npm install playwright && npx playwright install chromium && node test_web/test_page.js
const { chromium } = require('playwright');
const fs = require('fs');
const path = require('path');

const page_html = fs.readFileSync(path.join(__dirname, '../web/index.html'));
const settings = [
  { id: 'v_kp', label: 'Geschwindigkeit Kp', value: 12, min: 0, max: 100, step: 1 },
  { id: 'a_kd', label: 'Winkel Kd', value: 15, min: 0, max: 100, step: 1 }];

let failed = 0;
function check(name, condition) {
  console.log(condition ? 'ok   ' : 'FAIL ', name);
  if (!condition) failed++;
}

(async () => {
  const browser = await chromium.launch();
  const context = await browser.newContext({ viewport: { width: 390, height: 780 }, hasTouch: true, isMobile: true });
  const page = await context.newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));

  // the robot
  let messages = [], program = 0, recorder = 0, recorded = 0, mute = false, connections = 0;
  const status = () => `!${program} -3.2 1.4 1 0.25 ${Math.round(Date.now() / 10 % 1e7)} 3 2 0.98 20 ${recorder} ${recorded}`;
  await page.route('http://192.168.4.1/', route => route.fulfill({ contentType: 'text/html; charset=utf-8', body: page_html }));
  await page.route('http://192.168.4.1/recording.csv', route => route.fulfill({ contentType: 'text/csv', body: '# test\n' }));
  await page.routeWebSocket(/\/ws$/, socket => {
    connections++;
    if (!mute) socket.send(JSON.stringify(settings));
    socket.onMessage(message => {
      if (mute) return;
      messages.push(message);
      if (message[0] === 'p') program = message === 'p stop' ? 3 : 1;
      if (message === 'r') { recorder = 1; recorded = 1000; }
      if (message[0] === '?' || message[0] === 'p') socket.send(status());
    });
  });
  const last = type => messages.filter(message => message[0] === type).at(-1);

  await page.goto('http://192.168.4.1/');
  await page.waitForSelector('#status.ok');
  await page.waitForTimeout(400);
  check('nothing is sent without touching', !last('d'));

  const pad = await page.locator('#pad').boundingBox();
  const x = pad.x + pad.width / 2, y = pad.y + pad.height / 2;
  const move = async degree => {
    await page.mouse.move(x + 150 * Math.cos(degree * Math.PI / 180), y - 150 * Math.sin(degree * Math.PI / 180));
    await page.waitForTimeout(250);
    return last('d').split(' ').slice(1).map(Number);
  };
  await page.mouse.move(x, y);
  await page.mouse.down();
  let [forward, right] = await move(90);
  check('forward with full speed', forward === 1 && right === 0);
  [forward, right] = await move(10);
  check('only turns close to the horizontal axis', forward === 0 && right > 0.4);
  [forward, right] = await move(45);
  check('both directions', forward > 0.3 && right > 0.3);
  await page.mouse.up();
  await page.waitForTimeout(150);
  check('stops when released', last('d').split(' ').slice(1).every(value => Number(value) === 0));
  check('angle', (await page.textContent('#sensor')).includes('Winkel -3.2°'));

  const quick = page.locator('#quick button');
  const names = await quick.evaluateAll(buttons => buttons.map(button => button.dataset.program));
  for (let i = 0; i < names.length; i++) {
    await quick.nth(i).click();
    await page.waitForFunction(i => document.querySelectorAll('#quick button')[i].className === 'running', i);
    check('button ' + names[i], last('p') === 'p ' + names[i] && await page.locator('#quick .running').count() === 1);
  }
  await quick.last().click();
  await page.waitForFunction(() => !document.querySelector('#quick .running'));
  check('second click stops', last('p') === 'p stop' && await quick.last().getAttribute('aria-label') === 'Tanzen');
  await quick.first().click();
  await page.waitForSelector('#quick .running');
  program = 2;
  await page.waitForFunction(() => !document.querySelector('#quick .running'));
  check('icon returns when the program is done', await quick.first().locator('path').count() === 2);
  await page.setViewportSize({ width: 320, height: 568 });
  check('drive page fits on small phones', await page.evaluate(() => {
    const main = document.getElementById('drive');
    return main.scrollHeight <= main.clientHeight && main.scrollWidth <= main.clientWidth;
  }));
  await page.setViewportSize({ width: 390, height: 780 });

  await page.click('nav >> text=Programme');
  await page.click('text=Quadrat fahren');
  await page.waitForTimeout(100);
  check('square', last('p') === 'p square 50' && (await page.textContent('#state')).startsWith('Läuft'));
  await page.click('text=Stopp');
  await page.waitForTimeout(100);
  check('stop', last('p') === 'p stop' && await page.textContent('#state') === 'Abgebrochen');
  await page.setViewportSize({ width: 320, height: 568 });
  await page.evaluate(() => document.getElementById('programs').scrollTo(0, 999));
  const stop = await page.locator('#stop').boundingBox();
  check('stop is always visible on small phones', stop.y > 0 && stop.y + stop.height < 568);
  check('no horizontal scrolling', await page.evaluate(() => document.documentElement.scrollWidth <= 320));
  await page.setViewportSize({ width: 390, height: 780 });

  await page.click('nav >> text=Test');
  await page.locator('#testRun').scrollIntoViewIfNeeded();
  const button = await page.locator('#testRun').boundingBox();
  await page.mouse.move(button.x + 50, button.y + 20);
  await page.mouse.down();
  await page.waitForTimeout(350);
  check('motor test', last('m') === 'm 0.5');
  await page.mouse.up();
  await page.waitForTimeout(150);
  check('motor test stops', last('m') === 'm 0');
  check('no download without recording', !await page.isVisible('#download'));
  await page.click('#record');
  await page.waitForTimeout(400);
  check('recording', last('r') === 'r' && await page.isDisabled('#record')
    && (await page.textContent('#recordState')).includes('50 %'));
  recorder = 2;
  await page.waitForTimeout(400);
  if (process.env.SCREENSHOT) await page.screenshot({ path: process.env.SCREENSHOT, fullPage: true });
  const [download] = await Promise.all([page.waitForEvent('download'), page.click('#download')]);
  check('download ' + download.suggestedFilename(), /^brobot-[\d-]{19}\.csv$/.test(download.suggestedFilename()));

  await page.click('nav >> text=Einstellungen');
  await page.locator('#list input').first().fill('8');
  check('setting', last('s') === 's v_kp 8');

  await page.click('nav >> text=Fahren');
  await page.setViewportSize({ width: 740, height: 360 });
  check('no scrolling in landscape', await page.evaluate(() => {
    const main = document.getElementById('drive');
    return main.scrollHeight <= main.clientHeight;
  }));
  mute = true;
  await page.waitForTimeout(4600);
  // noticed after 4s, the next attempt is 1s later
  check('lost connection is shown', await page.evaluate(() => document.body.classList.contains('offline')));
  mute = false;
  await page.waitForTimeout(5500);
  check('connects again', connections > 1 && await page.isVisible('#status.ok'));

  check('no errors ' + errors, errors.length === 0);
  await browser.close();
  process.exit(failed ? 1 : 0);
})().catch(error => { console.log(error); process.exit(1); });
