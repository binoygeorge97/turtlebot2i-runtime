// page_test.js
//
// Drives the real keyboard page in a real (headless) browser against the
// pretend robot, and checks that the robot does what the keys say and stops
// when it should. Started by page_sim.sh, which sets up the world and passes
// what this needs in the environment. Needs Node and Playwright, so it runs
// on a development machine, not on the robot.
//
//   node page_test.js keys | stops | guards | blocked | bumper

const { chromium } = require('playwright');
const fs = require('fs');

const URL_BASE = process.env.TELEOP_URL;        // http://127.0.0.1:PORT/
const KEY = process.env.TELEOP_KEY;
const FAKE_PID = Number(process.env.FAKE_PID);
const FAKE_OUT = process.env.FAKE_OUT;
const STOP_FILE = process.env.STOP_FILE;
const ARMED_FILE = process.env.ARMED_FILE;
const TELEOP_PID = Number(process.env.TELEOP_PID);
const SHOT = process.env.SHOT || '';

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let failures = 0;
function check(ok, what) {
  console.log(`  ${ok ? 'ok    ' : 'FAILED'}  ${what}`);
  if (!ok) failures += 1;
}

// Where the pretend robot really is: { x, y, heading } in metres and degrees.
async function truth() {
  process.kill(FAKE_PID, 'SIGUSR1');
  await sleep(120);
  const lines = fs.readFileSync(FAKE_OUT, 'utf8').split('\n').filter((l) => l.startsWith('truth'));
  const m = /truth: ([-+0-9.]+) m ahead, ([-+0-9.]+) m to the left, heading ([-+0-9.]+) deg/.exec(lines[lines.length - 1]);
  return { x: Number(m[1]), y: Number(m[2]), heading: Number(m[3]) };
}
const moved = (a, b) => Math.hypot(b.x - a.x, b.y - a.y);
async function still(what) {
  const a = await truth();
  await sleep(700);
  const b = await truth();
  check(moved(a, b) < 0.002 && Math.abs(b.heading - a.heading) < 0.3, what);
}

async function open(browser, key = KEY) {
  const page = await (await browser.newContext({
    viewport: { width: 1280, height: 800 },
    deviceScaleFactor: Number(process.env.SHOT_SCALE || 1),
  })).newPage();
  await page.goto(`${URL_BASE}#${key}`);
  await page.bringToFront();
  return page;
}
const text = (page, id) => page.locator(`#${id}`).innerText();
async function armed(page) { return (await text(page, 'banner')) === 'DRIVING ON'; }
async function arm(page) {
  await page.waitForFunction(() => !document.getElementById('arm').disabled, null, { timeout: 5000 });
  await page.keyboard.press('Enter');
  await sleep(100);
}

const scenarios = {
  // The keys do what they say, and letting go stops.
  async keys(browser) {
    const page = await open(browser);
    await page.waitForFunction(() => document.getElementById('link').innerText === 'Connected');
    check(!(await armed(page)), 'driving is off when the page opens');
    check(!(await page.evaluate(() => location.href.includes('#'))), 'the key is taken out of the address bar');

    let a = await truth();
    await page.keyboard.down('KeyW'); await sleep(1000); await page.keyboard.up('KeyW');
    let b = await truth();
    check(moved(a, b) < 0.001, 'W does nothing while driving is off');

    await arm(page);
    check(await armed(page), 'Enter switches driving on');
    a = await truth();
    await page.keyboard.down('KeyW'); await sleep(3000);
    if (SHOT) await page.screenshot({ path: SHOT });
    await page.keyboard.up('KeyW'); await sleep(600);
    b = await truth();
    console.log(`          W for 3 s: ${(b.x - a.x).toFixed(3)} m ahead, ${(b.y - a.y).toFixed(3)} m left, turned ${(b.heading - a.heading).toFixed(2)} deg`);
    check(b.x - a.x > 0.10 && b.x - a.x < 0.16, 'W for 3 s drives 10 to 16 cm forward');
    check(Math.abs(b.heading - a.heading) < 1.0, '...and holds its heading within a degree');
    await still('letting go of W stops the robot');

    a = await truth();
    await page.keyboard.down('KeyA'); await sleep(2000); await page.keyboard.up('KeyA'); await sleep(600);
    b = await truth();
    console.log(`          A for 2 s: turned ${(b.heading - a.heading).toFixed(1)} deg, moved ${moved(a, b).toFixed(3)} m`);
    check(b.heading - a.heading > 20 && b.heading - a.heading < 45, 'A for 2 s turns 20 to 45 degrees left');
    check(moved(a, b) < 0.01, '...on the spot');

    a = await truth();
    await page.keyboard.down('ArrowUp'); await page.keyboard.down('ArrowRight'); await sleep(3000);
    await page.keyboard.up('ArrowRight'); await page.keyboard.up('ArrowUp'); await sleep(600);
    b = await truth();
    console.log(`          up+right for 3 s: moved ${moved(a, b).toFixed(3)} m, turned ${(b.heading - a.heading).toFixed(1)} deg`);
    check(moved(a, b) > 0.06 && b.heading - a.heading < -8, 'forward with right curves to the right');

    a = await truth();
    await page.keyboard.down('KeyS'); await sleep(1000); await page.keyboard.up('KeyS');
    b = await truth();
    check(moved(a, b) < 0.001, 'S does nothing: there is no reverse');
    await still('the robot is at rest at the end');
  },

  // Everything that must stop the robot does.
  async stops(browser) {
    const page = await open(browser);
    await arm(page);

    await page.keyboard.down('KeyW'); await sleep(1500);
    await page.keyboard.press('Space'); await sleep(500);
    await still('Space stops the robot while W is still held');
    check(await armed(page), '...and driving stays switched on');
    await sleep(500);
    await still('W still held after Space does nothing');
    await page.keyboard.up('KeyW');
    let a = await truth();
    await page.keyboard.down('KeyW'); await sleep(1200); await page.keyboard.up('KeyW'); await sleep(500);
    check(moved(a, await truth()) > 0.02, 'W pressed afresh drives again');

    // The window loses the keyboard with W held down.
    await page.keyboard.down('KeyW'); await sleep(1200);
    const other = await browser.newPage();
    await other.goto('about:blank'); await other.bringToFront();
    await page.evaluate(() => window.dispatchEvent(new Event('blur')));
    await sleep(500);
    await still('losing the keyboard stops the robot');
    check(!(await armed(page)), '...and switches driving off');
    await other.close(); await page.bringToFront();
    await page.keyboard.up('KeyW');

    // The teleop server freezes with W held: only the drive program's own
    // time limit can stop the robot now.
    await arm(page);
    await page.keyboard.down('KeyW'); await sleep(1500);
    process.kill(TELEOP_PID, 'SIGSTOP');
    await sleep(450);
    await still('the drive program stops by itself when requests stop coming (server frozen)');
    process.kill(TELEOP_PID, 'SIGCONT');
    await sleep(1500);
    await page.keyboard.up('KeyW');
    await sleep(500);

    // The page is closed with W held.
    const page2 = await open(browser);
    await page.close();
    await page2.waitForFunction(() => document.getElementById('link').innerText === 'Connected', null, { timeout: 8000 });
    await arm(page2);
    await page2.keyboard.down('KeyW'); await sleep(1500);
    a = await truth();
    await page2.close();
    await sleep(500);
    await still('closing the page stops the robot');

    // Esc locks.
    const page3 = await open(browser);
    await arm(page3);
    await page3.keyboard.down('KeyW'); await sleep(1200);
    await page3.keyboard.press('Escape'); await sleep(600);
    await still('Esc stops the robot');
    check(fs.existsSync(STOP_FILE), '...creates the stop file');
    check(!fs.existsSync(ARMED_FILE), '...and the drive program drops the armed marker: locked');
    await page3.keyboard.up('KeyW');
    await arm(page3);
    a = await truth();
    await page3.keyboard.down('KeyW'); await sleep(1200); await page3.keyboard.up('KeyW');
    check(moved(a, await truth()) < 0.001, 'locked: W does nothing');
    const why = await text(page3, 'why');
    console.log(`          the page says: ${why}`);
    check(/stop file|locked/i.test(why), 'the page says why');
  },

  // Who may drive.
  async guards(browser) {
    const wrong = await open(browser, 'notthekey999');
    await wrong.waitForFunction(() => document.getElementById('link').innerText === 'Refused', null, { timeout: 5000 });
    check(true, 'a wrong key is refused');
    check(await wrong.locator('#arm').isDisabled(), '...and its page cannot switch driving on');
    await wrong.close();

    const first = await open(browser);
    await first.waitForFunction(() => document.getElementById('link').innerText === 'Connected');
    const second = await open(browser);
    await second.waitForFunction(() => document.getElementById('link').innerText === 'Watching', null, { timeout: 5000 });
    check(true, 'a second page with the key can only watch');
    check(await second.locator('#arm').isDisabled(), '...its driving switch is disabled');
    let a = await truth();
    await second.keyboard.down('KeyW'); await sleep(1000); await second.keyboard.up('KeyW');
    check(moved(a, await truth()) < 0.001, '...and its keys do nothing');

    await first.bringToFront();
    await arm(first);
    await first.keyboard.down('KeyW'); await sleep(1200);
    await second.locator('#stop').click();   // moves the keyboard to the second page too
    await sleep(500);
    await still('the watching page can stop the robot, though the driver still holds W');
    await first.keyboard.up('KeyW');
    await first.close();
    await second.bringToFront();
    await second.waitForFunction(() => document.getElementById('link').innerText === 'Connected', null, { timeout: 5000 });
    check(!(await armed(second)), 'when the driver leaves, the watcher may drive, with driving still off');
    await arm(second);
    a = await truth();
    await second.keyboard.down('KeyW'); await sleep(1500); await second.keyboard.up('KeyW'); await sleep(500);
    check(moved(a, await truth()) > 0.03, '...and after switching it on, it drives');

    // A page from somewhere else, open in the same browser, tries to connect.
    const foreign = await (await browser.newContext()).newPage();
    await foreign.goto('about:blank');
    const result = await foreign.evaluate((url) => new Promise((resolve) => {
      const ws = new WebSocket(url);
      ws.onopen = () => resolve('opened');
      ws.onerror = () => resolve('refused');
    }), URL_BASE.replace('http', 'ws') + 'ws');
    check(result === 'refused', 'a WebSocket from a page that this server did not serve is refused');
  },

  // Something appears ahead while W is held (the watcher says so 9 s after the world started).
  async blocked(browser) {
    const page = await open(browser);
    await arm(page);
    await page.keyboard.down('KeyW');
    await sleep(1500);
    const before = await truth();
    await page.waitForFunction(() => /obstacle/.test(document.getElementById('why').innerText), null, { timeout: 12000 });
    check(moved(before, await truth()) > 0.02, 'it was driving until then');
    await sleep(300);
    await still('the robot stops when the watcher reports something ahead, W still held');
    const why = await text(page, 'why');
    console.log(`          the page says: ${why}`);
    check(/obstacle ahead/.test(why), 'the page says why');
    check(await armed(page), 'driving stays on');
    await page.keyboard.up('KeyW');
    const a = await truth();
    await page.keyboard.down('KeyD'); await sleep(1500); await page.keyboard.up('KeyD'); await sleep(500);
    const b = await truth();
    check(b.heading - a.heading < -10, 'turning on the spot still works, to steer away');
  },

  // The bumper is pressed while W is held (9 s after the world started).
  async bumper(browser) {
    const page = await open(browser);
    await arm(page);
    await page.keyboard.down('KeyW');
    await page.waitForFunction(() => /bumper/.test(document.getElementById('why').innerText), null, { timeout: 12000 });
    await sleep(300);
    await still('the robot stops on a bumper press');
    await page.keyboard.up('KeyW');
    await sleep(1500);   // the bumper has been let go by now
    const a = await truth();
    await page.keyboard.down('KeyW'); await sleep(1200); await page.keyboard.up('KeyW');
    check(moved(a, await truth()) < 0.001, 'it stays locked after the bumper is released');
    const why = await text(page, 'why');
    console.log(`          the page says: ${why}`);
    check(/safety stop.*bumper/i.test(why), 'the page says why, and that it needs a release');
  },
};

(async () => {
  const name = process.argv[2];
  if (!scenarios[name]) { console.error('usage: node page_test.js keys|stops|guards|blocked|bumper'); process.exit(2); }
  const browser = await chromium.launch();
  try {
    await scenarios[name](browser);
  } catch (error) {
    console.log(`  FAILED  ${name} did not run to the end: ${error.message.split('\n')[0]}`);
    failures += 1;
  }
  await browser.close();
  process.exit(failures ? 1 : 0);
})();
