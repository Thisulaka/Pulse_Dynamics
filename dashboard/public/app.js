/* =====================================================================
   Smart Posture Trainer — website logic

   Talks to server.js over a WebSocket (/ws):
     server -> page   hello      {connected, threshold, sideThreshold, readings[]}
                      reading    {reading}                     every new reading
                      device     {connected}                   ESP32 came / went
                      threshold  {threshold, sideThreshold}    a limit changed
     page -> server   {"threshold": 25} {"sideThreshold": 20}  sliders moved
                      {"cmd": "calibrate" | "hapticsOn" | "hapticsOff" | "snooze"}

   A reading looks like:
     { t, state, fwd, side, angle, bpm, motor, haptics, hrAlarm, warn, drift, trend, limit, sideLimit }
     state = IDLE | CALIBRATING | GOOD | FORWARD | SIDEWAYS | ERROR
   ===================================================================== */

const $ = id => document.getElementById(id);
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

const WINDOW_MS = 60000;      // graph shows the last 60 s

let threshold = 25, sideThreshold = 20;
let hapticsOn = true;          // last known vibrator state from the device
let stateWas = '';             // to count each posture alert once
let history = [];             // readings shown on the graph
let lastTick = 0;
let motorOn = false;
let deviceConnected = false;
let session = { total: 0, good: 0, alerts: 0, warns: 0, drifts: 0 };
let warnWas = false, driftWas = false;   // to count each warning once, when it starts
let ws = null;

/* ---------------- connection to the server ---------------- */
function setConn(text, cls) {
  $('connText').textContent = text;
  $('connPill').className = 'pill' + (cls ? ' ' + cls : '');
}

function connect() {
  ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws');
  ws.onmessage = ev => {
    const m = JSON.parse(ev.data);
    if (m.type === 'hello') {
      history = m.readings;                       // fill the graph with the last minute
      setThreshold(m.threshold, m.sideThreshold);
      setDevice(m.connected);
      if (history.length && m.connected) show(history[history.length - 1]);
      else { drawChart(); drawHr(); }
    }
    else if (m.type === 'reading')   onReading(m.reading);
    else if (m.type === 'device')    setDevice(m.connected);
    else if (m.type === 'threshold') { setThreshold(m.threshold, m.sideThreshold); drawChart(); }
  };
  ws.onclose = async () => {
    setConn('Server offline', 'err'); showNoDevice();
    // if the login has expired, go back to the login page
    try { if ((await fetch('/api/me')).status === 401) return location.replace('/login'); } catch (e) {}
    setTimeout(connect, 2000);
  };
}
function send(obj) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj)); }

function setDevice(connected) {
  deviceConnected = connected;
  setConn(connected ? 'Device connected' : 'Waiting for device', connected ? 'ok' : '');
  if (!connected) { lastTick = 0; showNoDevice(); resetStillness(); }
}
function setThreshold(v, side) {
  threshold = v;
  $('thr').value = v;
  $('thrVal').textContent = v + '°';
  if (typeof side === 'number') {
    sideThreshold = side;
    $('sideThr').value = side;
    $('sideThrVal').textContent = side + '°';
  }
}
function showNoDevice() {
  $('status').textContent = 'No data from device'; $('status').className = 'status';
  $('motor').classList.remove('on'); $('motorLabel').textContent = 'Idle'; $('motorHint').textContent = 'No data';
  $('heart').classList.remove('beat');
}

/* ---------------- a new reading arrives ---------------- */
function onReading(r) {
  if (!deviceConnected) setDevice(true);
  checkStillness(r);
  history.push(r);
  while (history.length && r.t - history[0].t > WINDOW_MS) history.shift();

  // session stats (since this page was opened) – only while the device is monitoring
  const monitoring = ['GOOD', 'FORWARD', 'SIDEWAYS'].includes(r.state);
  const bad = r.state === 'FORWARD' || r.state === 'SIDEWAYS';
  if (lastTick && monitoring) {
    const dt = Math.min(r.t - lastTick, 1000);
    session.total += dt;
    if (!bad) session.good += dt;
  }
  if (bad && r.state !== stateWas) session.alerts++;       // a new forward crouch / sideways tilt
  stateWas = r.state;
  motorOn = !!r.motor;
  if (r.warn && !warnWas) session.warns++;                 // early warning started
  if (r.drift && !driftWas) {                              // gradual slouch detected
    session.drifts++;
    showBanner('Sit up — you are slowly slouching',
      'Your forward lean has been rising steadily for the last few minutes (' +
      (r.trend !== null ? '+' + r.trend.toFixed(1) + '°/min' : 'rising') + '). Straighten up before it reaches the limit.', 'warn');
  }
  warnWas = !!r.warn; driftWas = !!r.drift;
  lastTick = r.t;

  show(r);
}
function show(r) {
  render({
    state: r.state, fwd: r.fwd, side: r.side, bpm: r.bpm,
    bad: r.state === 'FORWARD' || r.state === 'SIDEWAYS',
    warn: !!r.warn, trend: r.trend,
    motor: !!r.motor, haptics: !!r.haptics, hrAlarm: !!r.hrAlarm,
    dual: r.dual
  });
}

/* ---------------- rendering ---------------- */
const fmt = v => v === null ? '--' : v.toFixed(1) + '°';

const STATES = {
  IDLE:        ['Not calibrated', 'Sit upright, then hold the device button 1 s or press Calibrate.', 'status'],
  CALIBRATING: ['Calibrating…',   'Sit upright and stay still for about 2 seconds.',                 'status'],
  GOOD:        ['Good posture',   'Monitoring forward lean and sideways tilt.',                       'status good'],
  FORWARD:     ['Forward crouch', 'Leaning forward past the limit — straighten your neck and back.', 'status bad'],
  SIDEWAYS:    ['Sideways tilt',  'Tilting to one side past the limit — straighten up.',             'status bad'],
  ERROR:       ['Sensor error',   'MPU6050 not responding — check the wiring. The device keeps retrying.', 'status bad']
};

function render(s) {
  const info = STATES[s.state] || STATES.IDLE;

  // forward lean + status
  $('angle').textContent = s.fwd === null ? '--' : s.fwd.toFixed(1);
  const st = $('status');
  if (s.state === 'GOOD' && s.warn) { st.textContent = 'Getting close to the limit'; st.className = 'status warn'; }
  else { st.textContent = info[0]; st.className = info[2]; }

  // trend: how fast the forward lean is changing (deg per minute, over the last 3 minutes)
  const tr = $('trendText');
  if (s.trend === null || s.trend === undefined) { tr.textContent = s.fwd === null ? 'Trend: --' : 'Trend: measuring…'; tr.className = 'muted'; }
  else {
    const arrow = s.trend > 0.5 ? '↑ getting worse' : s.trend < -0.5 ? '↓ improving' : '→ steady';
    tr.textContent = 'Trend: ' + (s.trend > 0 ? '+' : '') + s.trend.toFixed(1) + '°/min ' + arrow;
    tr.className = 'muted' + (s.trend > 1.5 ? ' up' : '');
  }
  $('angleHint').textContent = 'Limits: ' + threshold + '° forward · ' + sideThreshold + '° sideways';

  // device card
  const md = $('tagMode');
  if (s.dual === 1)      { md.textContent = 'Dual (top + bottom)'; md.className = 'tag on'; }
  else if (s.dual === 0) { md.textContent = 'Single (top only)';   md.className = 'tag warn'; }
  else                   { md.textContent = '--';                  md.className = 'tag'; }
  $('modeName').textContent = info[0];
  $('modeHint').textContent = info[1];
  const side = $('tagSide');
  if (s.side === null) { side.textContent = '--'; side.className = 'tag'; $('valSide').textContent = '--'; }
  else {
    const a = Math.abs(s.side);
    side.textContent = a < 3 ? 'centred' : (s.side > 0 ? 'one side' : 'other side');
    side.className = 'tag' + (a > sideThreshold ? ' bad' : a > 0.7 * sideThreshold ? ' warn' : ' on');
    $('valSide').textContent = s.side.toFixed(1) + '°';
  }
  hapticsOn = s.haptics;
  $('tagHaptics').textContent = s.haptics ? 'on' : 'off';
  $('tagHaptics').className = 'tag' + (s.haptics ? ' on' : ' warn');
  $('btnHaptics').textContent = s.haptics ? 'Turn vibrator off' : 'Turn vibrator on';
  $('tagHrAlarm').textContent = s.hrAlarm ? 'ALARM' : 'normal';
  $('tagHrAlarm').className = 'tag' + (s.hrAlarm ? ' bad' : ' on');
  $('hrAlarmBox').hidden = !s.hrAlarm;

  // motor
  $('motor').classList.toggle('on', s.motor);
  $('motorLabel').textContent = s.motor ? 'Vibrating' : (s.haptics ? 'Idle' : 'Disabled');
  $('motorHint').textContent = s.motor ? 'Vibrating — straighten up'
    : s.haptics ? 'Motor is off' : (s.bad ? 'Bad posture, but the vibrator is switched off' : 'Vibrator switched off');

  // heart rate
  $('bpm').textContent = s.bpm === null ? '--' : Math.round(s.bpm);
  $('bpmHint').textContent = s.bpm === null ? 'No reading' : zone(s.bpm);
  const h = $('heart');
  h.classList.toggle('beat', s.bpm !== null);
  if (s.bpm !== null) h.style.setProperty('--beat', (60 / s.bpm).toFixed(2) + 's');

  drawFigure(s);
  drawChart();
  drawHr();
  renderStats();
}
function zone(bpm) {
  if (bpm < 60) return 'Below resting range';
  if (bpm <= 100) return 'Resting range';
  return 'Elevated';
}
function renderStats() {
  const sec = Math.floor(session.total / 1000);
  $('stTime').textContent = Math.floor(sec / 60) + ':' + String(sec % 60).padStart(2, '0');
  $('stGood').textContent = session.total ? Math.round(session.good / session.total * 100) + '%' : '--';
  $('stAlerts').textContent = session.alerts;
  $('stWarns').textContent = session.warns;
  $('stDrifts').textContent = session.drifts;
}

// Two body figures:
//   side view  – upper body leans by the forward/backward angle
//   front view – upper body tilts by the sideways angle
// Each turns amber near its limit and red past it.
function drawFigure(s) {
  const rad = a => Math.max(-60, Math.min(60, a || 0)) * Math.PI / 180;
  const set = (el, a) => { for (const k in a) el.setAttribute(k, a[k].toFixed(1)); };
  const L = 45, x1 = 60, y1 = 93;
  const zone = (v, lim) => v === null || v === undefined ? '' : Math.abs(v) > lim ? 'bad' : Math.abs(v) > 0.7 * lim ? 'warn' : '';

  // side view (forward / backward)
  const f = rad(s.fwd);
  const x2 = x1 + Math.sin(f) * L, y2 = y1 - Math.cos(f) * L;
  set($('segLow'), { x2: 60, y2: 93 });
  set($('segTop'), { x1, y1, x2, y2 });
  set($('head'), { cx: x2 + Math.sin(f) * 16, cy: y2 - Math.cos(f) * 16 });
  $('body-lines').setAttribute('class', 'body ' + (s.state === 'FORWARD' ? 'bad' : (s.fwd !== null && s.fwd > 0 ? zone(s.fwd, threshold) : '')));
  $('figFwd').textContent = s.fwd === null || s.fwd === undefined ? '--' : s.fwd.toFixed(1) + '°';

  // front view (sideways)
  const t = rad(s.side);
  const tx = x1 + Math.sin(t) * L, ty = y1 - Math.cos(t) * L;
  set($('fTorso'), { x1, y1, x2: tx, y2: ty });
  const sx = tx - Math.sin(t) * 8, sy = ty + Math.cos(t) * 8;            // shoulders just below the neck
  set($('fShoulders'), { x1: sx - Math.cos(t) * 18, y1: sy - Math.sin(t) * 18, x2: sx + Math.cos(t) * 18, y2: sy + Math.sin(t) * 18 });
  set($('fHead'), { cx: tx + Math.sin(t) * 16, cy: ty - Math.cos(t) * 16 });
  $('front-lines').setAttribute('class', 'body ' + (s.state === 'SIDEWAYS' ? 'bad' : zone(s.side, sideThreshold)));
  $('figSide').textContent = s.side === null || s.side === undefined ? '--' : s.side.toFixed(1) + '°';
}

/* ---------------- graphs (plain canvas, no libraries) ---------------- */
function prep(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== w * dpr || canvas.height !== h * dpr) { canvas.width = w * dpr; canvas.height = h * dpr; }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}
function plot(ctx, key, xOf, yOf, color, width, alpha) {
  ctx.beginPath();
  let pen = false;
  for (const p of history) {
    if (p[key] === null || p[key] === undefined) { pen = false; continue; }   // gap while not monitoring
    const x = xOf(p.t), y = yOf(p[key]);
    pen ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
    pen = true;
  }
  ctx.globalAlpha = alpha; ctx.strokeStyle = color; ctx.lineWidth = width;
  ctx.lineJoin = 'round'; ctx.stroke(); ctx.globalAlpha = 1;
}

function drawChart() {
  const { ctx, w, h } = prep($('chart'));
  const padL = 36, padB = 20, padT = 8, pw = w - padL - 6, ph = h - padT - padB;
  const now = history.length ? history[history.length - 1].t : Date.now();

  // y range: at least ±30°, grows if the readings go beyond it
  let max = Math.max(30, threshold + 5, sideThreshold + 5);
  for (const p of history) for (const k of ['fwd', 'side']) if (p[k] !== null && p[k] !== undefined) max = Math.max(max, Math.abs(p[k]) + 3);
  max = Math.ceil(max / 10) * 10;
  const xOf = t => padL + pw - (now - t) / WINDOW_MS * pw;
  const yOf = v => padT + ph / 2 - (v / max) * (ph / 2);

  // grid + labels
  ctx.font = '11px system-ui, sans-serif'; ctx.fillStyle = css('--muted'); ctx.strokeStyle = css('--line'); ctx.lineWidth = 1;
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  for (let v = -max; v <= max; v += max / 2) {
    ctx.beginPath(); ctx.moveTo(padL, yOf(v)); ctx.lineTo(padL + pw, yOf(v)); ctx.stroke();
    ctx.fillText(v + '°', padL - 6, yOf(v));
  }
  ctx.textAlign = 'center'; ctx.textBaseline = 'top';
  for (let sAgo = 0; sAgo <= 60; sAgo += 15) {
    ctx.fillText(sAgo === 0 ? 'now' : '-' + sAgo + 's', Math.min(xOf(now - sAgo * 1000), padL + pw - 10), padT + ph + 5);
  }

  // limit lines: forward (red, leaning forward only) and sideways (amber, both directions)
  ctx.setLineDash([5, 4]); ctx.globalAlpha = 0.8;
  ctx.strokeStyle = css('--bad');
  ctx.beginPath(); ctx.moveTo(padL, yOf(threshold)); ctx.lineTo(padL + pw, yOf(threshold)); ctx.stroke();
  ctx.strokeStyle = css('--warn'); ctx.globalAlpha = 0.6;
  for (const v of [sideThreshold, -sideThreshold]) {
    ctx.beginPath(); ctx.moveTo(padL, yOf(v)); ctx.lineTo(padL + pw, yOf(v)); ctx.stroke();
  }
  ctx.setLineDash([]); ctx.globalAlpha = 1;

  // series
  ctx.save(); ctx.beginPath(); ctx.rect(padL, padT, pw, ph); ctx.clip();
  plot(ctx, 'side', xOf, yOf, css('--muted'), 1.5, 0.7);
  plot(ctx, 'fwd', xOf, yOf, css('--accent'), 2.5, 1);
  ctx.restore();
}

function drawHr() {
  const { ctx, w, h } = prep($('hrChart'));
  const vals = history.filter(p => p.bpm !== null).map(p => p.bpm);
  if (vals.length < 2) return;
  const lo = Math.min(...vals) - 5, hi = Math.max(...vals) + 5;
  const now = history[history.length - 1].t;
  plot(ctx, 'bpm', t => w - (now - t) / WINDOW_MS * w, v => h - 4 - (v - lo) / (hi - lo) * (h - 8), css('--heart'), 2, 1);
}

/* ---------------- movement reminder ----------------
   If the posture angle stays within STILL_TOLERANCE degrees of the same
   value for the chosen number of minutes, the person has not moved:
   show a banner, play a sound, vibrate the phone and send a notification.
   It repeats every N minutes until they move.                              */
const STILL_TOLERANCE = 5;           // degrees of change that count as "moved"
let remindMinutes = 15;              // 0 = off (set by the dropdown)
let still = { anchor: null, since: 0 };

function resetStillness() {
  still.anchor = null;
  $('stStill').textContent = '--';
}

function checkStillness(r) {
  if (!remindMinutes || r.angle === null) { resetStillness(); return; }

  // moved more than the tolerance -> start counting again from here
  if (still.anchor === null || Math.abs(r.angle - still.anchor) > STILL_TOLERANCE) {
    still.anchor = r.angle;
    still.since = r.t;
    hideReminder();
  }

  const ms = r.t - still.since;
  const sec = Math.floor(ms / 1000);
  $('stStill').textContent = Math.floor(sec / 60) + ':' + String(sec % 60).padStart(2, '0');

  if (ms >= remindMinutes * 60000) {
    showReminder(remindMinutes);
    still.since = r.t;               // next reminder after another N minutes
  }
}

function showReminder(minutes) {
  showBanner('Time to move!', 'You have stayed in the same position for ' + minutes +
    (minutes === 1 ? ' minute' : ' minutes') + '. Stand up, stretch and walk around for a minute.', '');
}

// banner at the top + sound + phone vibration + system notification
// kind: '' = red (move reminder), 'warn' = amber (slow slouch)
function showBanner(title, text, kind) {
  $('reminderTitle').textContent = title;
  $('reminderText').textContent = text;
  $('reminder').className = 'reminder' + (kind ? ' ' + kind : '');
  $('reminder').hidden = false;
  window.scrollTo({ top: 0, behavior: 'smooth' });
  beep();
  if (navigator.vibrate) navigator.vibrate([300, 150, 300]);          // phones (Android)
  if ('Notification' in window && Notification.permission === 'granted') {
    try { new Notification(title, { body: text, tag: 'posture-' + (kind || 'move') }); } catch (e) {}
  }
}
function hideReminder() { $('reminder').hidden = true; }

// short two-tone alert sound (no sound file needed)
let audio = null;
function beep() {
  try {
    audio = audio || new (window.AudioContext || window.webkitAudioContext)();
    [0, 0.35].forEach((at, i) => {
      const o = audio.createOscillator(), g = audio.createGain();
      o.frequency.value = i ? 660 : 880;
      g.gain.setValueAtTime(0.25, audio.currentTime + at);
      g.gain.exponentialRampToValueAtTime(0.001, audio.currentTime + at + 0.3);
      o.connect(g); g.connect(audio.destination);
      o.start(audio.currentTime + at); o.stop(audio.currentTime + at + 0.3);
    });
  } catch (e) {}
}
// browsers only allow sound after the user has tapped the page once
document.addEventListener('click', () => {
  try { audio = audio || new (window.AudioContext || window.webkitAudioContext)(); audio.resume(); } catch (e) {}
}, { once: true });

// System notifications only work on http://localhost (or https).
// On a phone opening http://<laptop-ip>:3000 the banner, sound and vibration still work.
function setupNotifyButton() {
  const btn = $('btnNotify');
  if (!('Notification' in window) || !window.isSecureContext) { btn.hidden = true; return; }
  const update = () => {
    btn.textContent = Notification.permission === 'granted' ? 'Notifications on' :
                      Notification.permission === 'denied' ? 'Notifications blocked' : 'Enable notifications';
    btn.disabled = Notification.permission !== 'default';
  };
  btn.addEventListener('click', () => Notification.requestPermission().then(update));
  update();
}

$('remind').addEventListener('change', e => {
  remindMinutes = +e.target.value;
  try { localStorage.setItem('remindMinutes', remindMinutes); } catch (err) {}
  resetStillness(); hideReminder();
});
$('reminderOk').addEventListener('click', hideReminder);
try {
  const saved = localStorage.getItem('remindMinutes');
  if (saved !== null) { remindMinutes = +saved; $('remind').value = saved; }
} catch (e) {}
setupNotifyButton();

/* ---------------- daily patterns ---------------- */
const two = n => String(n).padStart(2, '0');

async function loadSummary() {
  const day = $('patternDay').value;
  if (!day) return;
  let s;
  try { s = await (await fetch('/api/summary?day=' + day)).json(); } catch (e) { return; }

  // totals for the day
  const t = s.totals;
  const tot = $('dayTotals');
  tot.textContent = '';
  const add = (value, label) => {
    const d = document.createElement('div'); d.className = 'stat';
    d.innerHTML = '<div class="n"></div><div class="muted"></div>';
    d.firstChild.textContent = value; d.lastChild.textContent = label;
    tot.appendChild(d);
  };
  if (t) {
    const m = Math.round(t.minutes);
    add(m >= 60 ? Math.floor(m / 60) + 'h ' + (m % 60) + 'm' : m + ' min', 'Recorded');
    add(t.goodPct === null ? '--' : t.goodPct + '%', 'Good posture');
    add(t.alerts, 'Posture alerts');
    add(t.fwd + ' / ' + t.side, 'Forward / sideways');
    add(t.warns, 'Early warnings');
    add(t.drifts, 'Slow slouch caught');
    if (t.hrAlarms) add(t.hrAlarms, 'Heart-rate alarms');
  }

  // bar per hour: height = % of that hour in good posture
  const bars = $('bars');
  bars.textContent = '';
  const labels = document.createElement('div'); labels.className = 'bar-labels';
  for (const h of s.hours) {
    const col = document.createElement('div'); col.className = 'bar-col'; col.tabIndex = 0;
    const pct = h.goodPct === null ? 0 : h.goodPct;
    col.innerHTML = '<div class="bar-tip"></div><span class="pct"></span><div class="bar"></div>';
    col.querySelector('.pct').textContent = h.goodPct === null ? '' : pct + '%';
    const bar = col.querySelector('.bar');
    bar.style.height = Math.max(pct, 1) * 0.85 + '%';
    if (pct < 70) bar.classList.add('low');
    col.querySelector('.bar-tip').innerHTML =
      `<b>${two(h.hour)}:00–${two((h.hour + 1) % 24)}:00</b><br>` +
      `${h.goodPct === null ? '--' : h.goodPct + '%'} good · ${h.minutes} min<br>` +
      `${h.fwd} forward · ${h.side} sideways alerts<br>` +
      `${h.warns} early warnings · ${h.drifts} slow slouch<br>` +
      `avg forward lean ${h.avgLean === null ? '--' : h.avgLean + '°'}`;
    bars.appendChild(col);
    const lab = document.createElement('span'); lab.textContent = two(h.hour); labels.appendChild(lab);
  }
  if (!s.hours.length) bars.innerHTML = '<span class="muted" style="margin:auto">No data for this day</span>';
  bars.parentNode.querySelector('.bar-labels')?.remove();
  bars.after(labels);

  // insights
  const ul = $('insights');
  ul.textContent = '';
  for (const text of s.insights) { const li = document.createElement('li'); li.textContent = text; ul.appendChild(li); }
}
$('patternDay').addEventListener('change', loadSummary);

/* ---------------- saved files list ---------------- */
async function loadFiles() {
  try {
    const files = await (await fetch('/api/files')).json();
    // fill the day picker for daily patterns (keep the chosen day)
    const sel = $('patternDay'), chosen = sel.value;
    sel.textContent = '';
    for (const f of files.filter(f => f.summary)) {
      const o = document.createElement('option');
      o.value = o.textContent = f.name.replace('.csv', '');
      sel.appendChild(o);
    }
    if (chosen && [...sel.options].some(o => o.value === chosen)) sel.value = chosen;
    loadSummary();
    const box = $('files');
    box.textContent = '';
    if (!files.length) { box.textContent = 'Nothing saved yet.'; return; }
    for (const f of files) {
      const a = document.createElement('a');
      a.href = '/data/' + f.name;
      a.textContent = f.name + ' ';
      const s = document.createElement('small');
      s.textContent = f.size < 1048576 ? Math.ceil(f.size / 1024) + ' KB' : (f.size / 1048576).toFixed(1) + ' MB';
      a.appendChild(s);
      box.appendChild(a);
    }
  } catch (e) {}
}

/* ---------------- controls ---------------- */
$('thr').addEventListener('input', e => {
  setThreshold(+e.target.value);
  send({ threshold });
  drawChart();
});
$('sideThr').addEventListener('input', e => {
  setThreshold(threshold, +e.target.value);
  send({ sideThreshold });
  drawChart();
});
$('btnCal').addEventListener('click', () => send({ cmd: 'calibrate' }));
$('btnHaptics').addEventListener('click', () => send({ cmd: hapticsOn ? 'hapticsOff' : 'hapticsOn' }));
$('btnSnooze').addEventListener('click', () => send({ cmd: 'snooze' }));
window.addEventListener('resize', () => { drawChart(); drawHr(); });

drawChart();
connect();
loadFiles();
setInterval(loadFiles, 10000);
