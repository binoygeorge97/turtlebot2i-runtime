// teleop.js
//
// The laptop's side of keyboard driving. It tells the teleop server on the
// robot which keys are held, 20 times a second, and shows what comes back.
//
//   this page ──"d SEQ MS THROTTLE STEER"──▶ teleop_server ──▶ kobuki_drive
//
// Safety does not depend on this page. The drive program stops the robot
// when these messages stop for 300 ms, whatever the reason. What the page
// adds is stopping sooner when it can tell that it should:
//   * a key let go: zero is sent at once;
//   * the window loses the keyboard (another window clicked, tab hidden,
//     page closed): zero is sent and driving is switched off, because key
//     releases would not reach the page any more;
//   * nothing heard from the server for a second: driving is switched off.
// Driving is off until it is switched on, so opening the page moves nothing.

'use strict';

const SEND_EVERY_MS = 50;
const SERVER_QUIET_MS = 1000;
const NOTICE_SHOWN_S = 2.5;

const el = (id) => document.getElementById(id);

// ---- The key ----------------------------------------------------------------------
// It comes after "#" in the address the server printed. It is kept for this
// tab only and taken out of the address bar.
let key = (location.hash || '').replace(/^#/, '');
if (key) {
  sessionStorage.setItem('tb_teleop_key', key);
  history.replaceState(null, '', location.pathname);
} else {
  key = sessionStorage.getItem('tb_teleop_key') || '';
}

// ---- State ------------------------------------------------------------------------
let socket = null;
let welcome = null;          // the server's first answer; null until the key was accepted
let refused = '';            // why the server would not have us
let lastStatus = null;
let lastStatusAt = 0;
let armed = false;           // driving is switched on
let sequence = 0;
const held = new Set();      // 'up', 'left', 'right', 'down'
let stopHeld = false;        // after Space: ignore keys until all are released

const KEYS = {
  KeyW: 'up', ArrowUp: 'up',
  KeyA: 'left', ArrowLeft: 'left',
  KeyD: 'right', ArrowRight: 'right',
  KeyS: 'down', ArrowDown: 'down',
};

function wanted() {
  if (!armed || stopHeld) return { throttle: 0, steer: 0 };
  const steer = (held.has('left') ? 1 : 0) - (held.has('right') ? 1 : 0);
  return { throttle: held.has('up') ? 1 : 0, steer };
}

function sendDrive() {
  if (!socket || socket.readyState !== WebSocket.OPEN || !welcome || !welcome.driver) return;
  const w = wanted();
  sequence += 1;
  socket.send(`d ${sequence} ${performance.now().toFixed(1)} ${w.throttle} ${w.steer}`);
}

function sendWord(word) {
  if (socket && socket.readyState === WebSocket.OPEN && welcome) socket.send(word);
}

// ---- Switching driving on and off ----------------------------------------------------
function canDrive() {
  return Boolean(socket && socket.readyState === WebSocket.OPEN && welcome && welcome.driver &&
                 document.hasFocus() && document.visibilityState === 'visible');
}

function disarm(why) {
  const was = armed;
  armed = false;
  held.clear();
  stopHeld = false;
  if (was) sendDrive();   // one last message: zero
  if (was && why) el('arm-note').textContent = why;
  render();
}

function arm() {
  if (!canDrive()) return;
  armed = true;
  held.clear();
  stopHeld = false;
  el('arm-note').textContent = 'Driving is on. Hold W, A or D.';
  sendDrive();
  render();
}

function stopNow() {
  held.clear();
  stopHeld = true;         // keys still down do nothing until they are let go
  sendDrive();
  sendWord('stop');
  render();
}

function lockNow() {
  sendWord('lock');
  disarm('Stopped and locked. The robot stays locked until it is released at its own terminal.');
}

// ---- Keyboard ----------------------------------------------------------------------
window.addEventListener('keydown', (event) => {
  if (event.target instanceof HTMLInputElement) return;
  if (event.code === 'Space') { event.preventDefault(); if (!event.repeat) stopNow(); return; }
  if (event.code === 'Escape') { event.preventDefault(); if (!event.repeat) lockNow(); return; }
  if (event.code === 'Enter' || event.code === 'NumpadEnter') {
    event.preventDefault();
    if (!event.repeat) { if (armed) disarm('Driving switched off.'); else arm(); }
    return;
  }
  const name = KEYS[event.code];
  if (!name) return;
  event.preventDefault();
  if (event.repeat || !armed || stopHeld) return;
  if (event.ctrlKey || event.altKey || event.metaKey) return;   // a shortcut, not driving
  held.add(name);
  sendDrive();
  render();
});

window.addEventListener('keyup', (event) => {
  // A button that has the focus would take Space or Enter as a click.
  if (event.code === 'Space' || event.code === 'Enter') event.preventDefault();
  const name = KEYS[event.code];
  if (!name) return;
  held.delete(name);
  // After Space, driving resumes only once every key has been let go.
  if (stopHeld && held.size === 0) stopHeld = false;
  if (armed) sendDrive();
  render();
});

// Losing the keyboard means key releases are no longer seen: stop and switch off.
window.addEventListener('blur', () => disarm('Driving switched off: this window lost the keyboard.'));
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState !== 'visible') disarm('Driving switched off: the page was hidden.');
});
window.addEventListener('pagehide', () => disarm(''));

// After a click the button gives the focus back, so that Space and Enter
// keep their meaning here and do not "press" the button again.
const onClick = (id, action) => el(id).addEventListener('click', (event) => {
  event.currentTarget.blur();
  action();
});
onClick('arm', () => { if (armed) disarm('Driving switched off.'); else arm(); });
onClick('stop', stopNow);
onClick('lock', lockNow);
el('key-form').addEventListener('submit', (event) => {
  event.preventDefault();
  key = el('key-input').value.trim();
  sessionStorage.setItem('tb_teleop_key', key);
  refused = '';
  if (socket) socket.close(); else connect();
});

// ---- The connection to the teleop server ------------------------------------------------
function connect() {
  welcome = null;
  if (!key) { render(); return; }
  socket = new WebSocket(`ws://${location.host}/ws`);
  socket.addEventListener('open', () => socket.send(`hello ${key}`));
  socket.addEventListener('message', (event) => {
    let message;
    try { message = JSON.parse(event.data); } catch { return; }
    if (message.type === 'welcome') {
      welcome = message;
      refused = '';
      connectCamera();
    } else if (message.type === 'refused') {
      refused = message.why;
      if (refused === 'wrong key') { key = ''; sessionStorage.removeItem('tb_teleop_key'); }
    } else if (message.type === 'status') {
      lastStatus = message;
      lastStatusAt = performance.now();
      if (welcome) welcome.driver = message.driver;
    }
    render();
  });
  socket.addEventListener('close', () => {
    socket = null;
    welcome = null;
    disarm('Driving switched off: the connection to the robot was lost.');
    setTimeout(connect, 2000);
  });
}

// ---- The camera picture, from the viewer bridge if it is running ---------------------------
let cameraSocket = null;
let pictureUrl = '';
let lastPictureAt = 0;

function connectCamera() {
  if (cameraSocket || !welcome || !welcome.viewer_port) return;
  const ws = new WebSocket(`ws://${location.hostname}:${welcome.viewer_port}/ws`);
  ws.binaryType = 'arraybuffer';
  cameraSocket = ws;
  ws.addEventListener('message', (event) => {
    if (typeof event.data === 'string') return;
    const bytes = new Uint8Array(event.data);
    if (bytes.length < 24 || bytes[0] !== 1) return;   // 1 = a camera picture (viewer_protocol.hpp)
    const url = URL.createObjectURL(new Blob([bytes.subarray(24)], { type: 'image/jpeg' }));
    el('picture').src = url;
    if (pictureUrl) URL.revokeObjectURL(pictureUrl);
    pictureUrl = url;
    lastPictureAt = performance.now();
  });
  ws.addEventListener('close', () => {
    cameraSocket = null;
    setTimeout(connectCamera, 3000);
  });
}

// ---- Drawing ------------------------------------------------------------------------
function setText(id, text, cls) {
  const node = el(id);
  node.textContent = text;
  node.className = cls || '';
}

function whyNotMoving(s) {
  // The most basic reason first. Returns [text, isBad] or null.
  if (!key) return ['Enter the key that the teleop server printed.', false];
  if (refused) return [`The teleop server refused this page: ${refused}.`, true];
  if (!socket || !welcome) return ['Not connected to the teleop server on the robot.', true];
  if (!s) return null;
  if (!s.driver) return ['Someone else is driving. This page can watch, stop and lock.', false];
  if (!s.drive.answering) return ['The drive program on the robot is not running.', true];
  if (s.drive.fault) return [`Locked after a safety stop: ${s.drive.fault}. It has to be released at the robot's terminal.`, true];
  if (s.drive.blocked) return [`The robot will not move: ${s.drive.blocked}.`, true];
  if (s.base.alive && s.base.budget_s > 0 && s.base.used_s >= s.base.budget_s) {
    return ['The motion time for this start of the drive program is used up.', true];
  }
  if (s.drive.notice && s.drive.notice_age_s < NOTICE_SHOWN_S) {
    const text = s.drive.notice.replace(/^refused /, 'Not moving: ').replace(/^stopped \d+ manual .*reason=/, 'Stopped: ');
    return [text, false];
  }
  if (s.drive.state && s.drive.state !== 'idle' && s.drive.state !== 'manual') {
    return ['The robot is carrying out a move that something else asked for.', false];
  }
  return null;
}

function render() {
  const now = performance.now();
  const connected = Boolean(socket && welcome);
  const statusFresh = lastStatus && now - lastStatusAt < SERVER_QUIET_MS;
  const s = connected && statusFresh ? lastStatus : null;

  if (!connected) setText('link', refused ? 'Refused' : 'Connecting…', refused ? 'pill down' : 'pill wait');
  else if (!statusFresh) setText('link', 'Waiting…', 'pill wait');
  else setText('link', s.driver ? 'Connected' : 'Watching', 'pill live');

  el('key-card').hidden = Boolean(key);

  const armButton = el('arm');
  armButton.disabled = !armed && !canDrive();
  armButton.classList.toggle('on', armed);
  armButton.firstChild.textContent = armed ? 'Driving is ON ' : 'Start driving ';

  const banner = el('banner');
  banner.hidden = !connected;
  banner.textContent = armed ? 'DRIVING ON' : 'driving off';
  banner.classList.toggle('off', !armed);

  const w = wanted();
  for (const node of document.querySelectorAll('.key')) {
    const name = node.dataset.key;
    const down = armed && !stopHeld && name !== 'down' &&
                 ((name === 'up' && w.throttle > 0) || (name === 'left' && w.steer > 0) ||
                  (name === 'right' && w.steer < 0));
    node.classList.toggle('down', down);
  }

  const why = whyNotMoving(s);
  const whyNode = el('why');
  whyNode.hidden = !why;
  if (why) { whyNode.textContent = why[0]; whyNode.classList.toggle('bad', why[1]); }

  el('picture-note').hidden = now - lastPictureAt < 2000 && lastPictureAt > 0;
  el('picture-note').textContent = !connected ? 'Not connected.'
      : (welcome.viewer_port ? 'No camera picture. It comes from the viewer bridge, which is not running or not reachable.'
                             : 'The camera picture is switched off.');

  if (welcome) {
    el('limits').textContent =
        `Forward ${(welcome.forward_m_s * 100).toFixed(1)} cm/s. Turning on the spot ${welcome.spin_deg_s.toFixed(0)}°/s. ` +
        `Forward with a turn ${(welcome.arc_m_s * 100).toFixed(1)} cm/s and ${welcome.arc_deg_s.toFixed(1)}°/s. ` +
        `The robot stops by itself ${welcome.timeout_ms.toFixed(0)} ms after this page falls silent.`;
    el('lock').disabled = !welcome.can_lock;
    el('lock').title = welcome.can_lock ? 'Stop and lock the robot (Esc)'
                                        : 'The teleop server was started without --stop-file, so it cannot lock';
  }

  if (!s) {
    for (const id of ['asked', 'measured', 'ahead', 'sides', 'budget', 'battery', 'lag']) setText(id, '–');
    return;
  }
  const turn = (degPerS) => Math.abs(degPerS) < 0.05 ? 'no turn'
      : `${Math.abs(degPerS).toFixed(1)}°/s ${degPerS > 0 ? 'left' : 'right'}`;
  setText('asked', `${(s.asked.v * 100).toFixed(1)} cm/s, ${turn(s.asked.w_deg_s)}`);
  const b = s.base;
  if (!b.alive) {
    setText('measured', 'no data from the drive program', 'warn');
    for (const id of ['ahead', 'sides', 'budget', 'battery']) setText(id, '–');
  } else {
    setText('measured', `${(b.v_measured * 100).toFixed(1)} cm/s, ${turn(b.w_measured_deg_s)}`);
    if (!b.watcher_used) setText('ahead', 'nothing is watching', 'warn');
    else if (!b.watcher_fresh) setText('ahead', 'watcher silent', 'bad');
    else if (!b.watcher_clear) setText('ahead', b.nearest_mm ? `blocked at ${(b.nearest_mm / 10).toFixed(0)} cm` : 'blocked', 'bad');
    else setText('ahead', b.nearest_mm ? `clear, nearest ${(b.nearest_mm / 10).toFixed(0)} cm` : 'clear', 'good');
    const side = (mm) => mm ? `${(mm / 10).toFixed(0)} cm` : 'open';
    setText('sides', `left ${side(b.left_mm)}, right ${side(b.right_mm)}`);
    const left = Math.max(0, b.budget_s - b.used_s);
    setText('budget', `${left.toFixed(0)} s of ${b.budget_s.toFixed(0)} s`, left < 10 ? 'warn' : '');
    setText('battery', `${b.battery_v.toFixed(1)} V`);
  }
  setText('lag', s.dropped ? `${s.late_ms.toFixed(0)} ms late, ${s.dropped} dropped` : `${s.late_ms.toFixed(0)} ms late`,
          s.late_ms > 100 ? 'warn' : '');
}

// ---- Clockwork ----------------------------------------------------------------------
setInterval(() => {
  if (armed) {
    if (!canDrive()) disarm('Driving switched off: this window lost the keyboard.');
    else if (performance.now() - lastStatusAt > SERVER_QUIET_MS) disarm('Driving switched off: the robot stopped answering.');
    else sendDrive();
  }
}, SEND_EVERY_MS);
setInterval(render, 200);

connect();
render();
