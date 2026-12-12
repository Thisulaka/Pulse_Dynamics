/* =====================================================================
   Smart Posture Trainer — server

   Run:   npm install      (first time only)
          npm start
   Open:  http://localhost:3000   -> log in with the username / password set in .env

   What this file does
     1. Serves the website in the  public/  folder.
     2. Receives readings from the ESP32 (WebSocket at  /device).
     3. Saves every reading to a CSV file in the  data/  folder (one file per day).
     4. Pushes every reading live to all open browsers (WebSocket at  /ws).
     5. Passes commands from the website on to the ESP32: limits, calibrate,
        vibrator on/off, silence the heart-rate alarm.
     6. Login: the dashboard, the live data and the CSV downloads need a
        username + password. The ESP32 must send the DEVICE_KEY.

   Message from the ESP32 (5 per second):
     {"state":"GOOD","fwd":3.2,"side":-1.0,"bpm":72,"motor":0,"haptics":1,"hrAlarm":0,
      "warn":0,"drift":0,"trend":0.4,"limit":25,"sideLimit":20}
     fwd / side / bpm / trend are null when not available
   ===================================================================== */

require('./load-env');              // reads settings from .env (not committed)
const express = require('express');
const http = require('http');
const fs = require('fs');
const os = require('os');
const path = require('path');
const crypto = require('crypto');
const { WebSocketServer } = require('ws');

/* ======================= LOGIN SETTINGS =======================
   Set in a .env file (copy .env.example) or as environment variables.
   There are no built-in defaults, so the server will not start with a
   guessable password. */
const USERNAME   = process.env.POSTURE_USER;
const PASSWORD   = process.env.POSTURE_PASSWORD;
const DEVICE_KEY = process.env.POSTURE_KEY;        // same value as DEVICE_KEY in the firmware's secrets.h
const missing = ['POSTURE_USER', 'POSTURE_PASSWORD', 'POSTURE_KEY'].filter(k => !process.env[k]);
if (missing.length) {
  console.error(`Missing ${missing.join(', ')}. Copy .env.example to .env and fill in your own values.`);
  process.exit(1);
}
const SESSION_HOURS = 12;          // stay logged in this long
/* ============================================================================ */

const PORT = process.env.PORT || 3000;
const DATA_DIR = path.join(__dirname, 'data');
const KEEP_MS = 60000;          // readings kept in memory for the live graph
const DEVICE_TIMEOUT = 5000;    // device counts as gone after this much silence

fs.mkdirSync(DATA_DIR, { recursive: true });

/* ----------------------------- state ----------------------------- */
let recent = [];                // last 60 s of readings
let threshold = 25;             // forward-lean limit in degrees (set from the website)
let sideThreshold = 20;         // sideways-tilt limit in degrees
let device = null;              // the ESP32's socket, or null
let deviceSeen = 0;
const browsers = new Set();

/* --------------------------- CSV storage -------------------------- */
const pad = (n, w = 2) => String(n).padStart(w, '0');
const dayName = d => `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}`;
const timeName = d => `${dayName(d)} ${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}.${pad(d.getMilliseconds(), 3)}`;

const CSV_HEADER = 'time,state,fwd_deg,side_deg,heart_bpm,vibrating,vibrator_on,hr_alarm,' +
                   'fwd_limit_deg,side_limit_deg,early_warning,drift_warning,trend_deg_per_min';
const DAY_FILE = /^\d{4}-\d{2}-\d{2}\.csv$/;              // e.g. 2026-10-11.csv
const ANY_FILE = /^\d{4}-\d{2}-\d{2}(-old)?\.csv$/;       // also files from the older two-sensor version
let csvDay = '', csvStream = null;

function saveReading(r) {
  const d = new Date(r.t);
  const day = dayName(d);
  if (day !== csvDay) {                         // new day (or first reading) -> new file
    if (csvStream) csvStream.end();
    const file = path.join(DATA_DIR, day + '.csv');
    if (fs.existsSync(file)) {
      // a file written by an older version has different columns: keep it as  YYYY-MM-DD-old.csv
      const first = fs.readFileSync(file, 'utf8').split('\n', 1)[0];
      if (first !== CSV_HEADER) fs.renameSync(file, path.join(DATA_DIR, day + '-old.csv'));
    }
    if (!fs.existsSync(file)) fs.writeFileSync(file, CSV_HEADER + '\n');
    csvStream = fs.createWriteStream(file, { flags: 'a' });
    csvDay = day;
  }
  const cell = v => (v === null || v === undefined ? '' : v);
  csvStream.write([timeName(d), r.state, cell(r.fwd), cell(r.side), cell(r.bpm), r.motor, r.haptics, r.hrAlarm,
                   cell(r.limit), cell(r.sideLimit), r.warn, r.drift, cell(r.trend)].join(',') + '\n');
}

/* ------------------------ daily pattern summary --------------------
   Reads one day's CSV and works out, for every hour of the day:
     - minutes monitored, % of that time in GOOD posture
     - forward-crouch alerts, sideways-tilt alerts, early warnings, slow-slouch warnings
     - average forward lean, heart-rate alarms
   Then picks out simple insights (worst hour, best hour, morning vs afternoon). */
const MONITORING = new Set(['GOOD', 'FORWARD', 'SIDEWAYS']);

function summarizeDay(day) {
  const file = path.join(DATA_DIR, day + '.csv');
  if (!fs.existsSync(file)) return null;
  const lines = fs.readFileSync(file, 'utf8').split('\n');
  const col = {};
  lines[0].split(',').forEach((name, i) => (col[name] = i));
  if (col.state === undefined) return null;     // not a file from this version

  const hours = Array.from({ length: 24 }, (_, h) => ({
    hour: h, ms: 0, goodMs: 0, leanMs: 0, fwd: 0, side: 0, warns: 0, drifts: 0, hrAlarms: 0 }));
  let prevT = 0, prevState = '', prevWarn = 0, prevDrift = 0, prevHr = 0;

  for (let i = 1; i < lines.length; i++) {
    const c = lines[i].split(',');
    if (c.length < 8) continue;
    const t = new Date(c[col.time].replace(' ', 'T')).getTime();
    if (!isFinite(t)) continue;
    const H = hours[+c[col.time].slice(11, 13)];
    const st = c[col.state];
    const fwd = c[col.fwd_deg] === '' ? null : +c[col.fwd_deg];
    const warn = +c[col.early_warning] || 0, drift = +c[col.drift_warning] || 0, hr = +c[col.hr_alarm] || 0;

    // time this reading covers; a gap over 5 s means the device was off
    const dt = prevT && t - prevT < 5000 ? t - prevT : 0;
    if (MONITORING.has(st) && dt > 0) {
      H.ms += dt;
      if (st === 'GOOD') H.goodMs += dt;
      if (fwd !== null) H.leanMs += Math.max(fwd, 0) * dt;
    }
    if (st === 'FORWARD' && prevState !== 'FORWARD') H.fwd++;     // count each alert once, when it starts
    if (st === 'SIDEWAYS' && prevState !== 'SIDEWAYS') H.side++;
    if (warn && !prevWarn) H.warns++;
    if (drift && !prevDrift) H.drifts++;
    if (hr && !prevHr) H.hrAlarms++;
    prevT = t; prevState = st; prevWarn = warn; prevDrift = drift; prevHr = hr;
  }

  const out = hours.filter(h => h.ms > 0 || h.fwd || h.side || h.warns || h.drifts || h.hrAlarms).map(h => ({
    hour: h.hour,
    minutes: +(h.ms / 60000).toFixed(1),
    goodPct: h.ms ? Math.round(h.goodMs / h.ms * 100) : null,
    avgLean: h.ms ? +(h.leanMs / h.ms).toFixed(1) : null,
    alerts: h.fwd + h.side, fwd: h.fwd, side: h.side,
    warns: h.warns, drifts: h.drifts, hrAlarms: h.hrAlarms
  }));

  const sum = k => out.reduce((a, h) => a + h[k], 0);
  const totalMs = hours.reduce((a, h) => a + h.ms, 0), goodMs = hours.reduce((a, h) => a + h.goodMs, 0);
  const label = h => `${pad(h)}:00–${pad((h + 1) % 24)}:00`;
  const insights = [];
  const enough = out.filter(h => h.minutes >= 5);            // ignore hours with very little data

  const worst = [...out].sort((a, b) => b.alerts - a.alerts)[0];
  if (worst && worst.alerts > 0) insights.push(`Most posture alerts between ${label(worst.hour)} (${worst.alerts}).`);
  if (sum('alerts') > 0) {
    const f = sum('fwd'), sd = sum('side');
    insights.push(f >= sd ? `Mostly forward crouching (${f} of ${f + sd} alerts).`
                          : `Mostly sideways tilting (${sd} of ${f + sd} alerts).`);
  }
  if (enough.length >= 2) {
    const best = [...enough].sort((a, b) => b.goodPct - a.goodPct)[0];
    const low = [...enough].sort((a, b) => a.goodPct - b.goodPct)[0];
    insights.push(`Best posture between ${label(best.hour)} (${best.goodPct}% good).`);
    if (low.hour !== best.hour) insights.push(`Weakest posture between ${label(low.hour)} (${low.goodPct}% good).`);
  }
  const am = enough.filter(h => h.hour < 12), pm = enough.filter(h => h.hour >= 12);
  const avgPct = list => list.reduce((a, h) => a + h.goodPct * h.minutes, 0) / list.reduce((a, h) => a + h.minutes, 0);
  if (am.length && pm.length) {
    const diff = Math.round(avgPct(pm) - avgPct(am));
    if (Math.abs(diff) >= 5) insights.push(`Posture is ${Math.abs(diff)}% ${diff < 0 ? 'worse' : 'better'} in the afternoon than in the morning.`);
  }
  if (sum('drifts') > 0) insights.push(`Slow slouching was caught early ${sum('drifts')} time${sum('drifts') === 1 ? '' : 's'}.`);
  if (sum('hrAlarms') > 0) insights.push(`Heart-rate alarm went off ${sum('hrAlarms')} time${sum('hrAlarms') === 1 ? '' : 's'}.`);
  if (!insights.length) insights.push(totalMs ? 'Not enough data yet to see a pattern — record for at least 10 minutes.' : 'No posture data recorded on this day.');

  return {
    day, hours: out, insights,
    totals: {
      minutes: +(totalMs / 60000).toFixed(1),
      goodPct: totalMs ? Math.round(goodMs / totalMs * 100) : null,
      alerts: sum('alerts'), fwd: sum('fwd'), side: sum('side'),
      warns: sum('warns'), drifts: sum('drifts'), hrAlarms: sum('hrAlarms')
    }
  };
}

/* ------------------------ handling a reading ---------------------- */
const num = v => (typeof v === 'number' && isFinite(v) ? v : null);
const STATES = new Set(['IDLE', 'CALIBRATING', 'GOOD', 'FORWARD', 'SIDEWAYS', 'ERROR']);

function handleReading(m) {
  const state = STATES.has(m.state) ? m.state : 'IDLE';
  const fwd = num(m.fwd), side = num(m.side);
  const r = {
    t: Date.now(),
    state,                           // IDLE | CALIBRATING | GOOD | FORWARD | SIDEWAYS | ERROR
    fwd, side,                       // forward lean / sideways tilt in degrees (null when not monitoring)
    angle: fwd,                      // used by the graph and the movement reminder
    bpm: num(m.bpm) > 0 ? Math.round(m.bpm) : null,
    motor: m.motor ? 1 : 0,          // vibration pattern running
    haptics: m.haptics ? 1 : 0,      // vibrator enabled (double-tap / dashboard switch)
    hrAlarm: m.hrAlarm ? 1 : 0,      // abnormal heart-rate alarm sounding
    warn: m.warn ? 1 : 0,            // early-warning zone
    drift: m.drift ? 1 : 0,          // slow slouch detected
    trend: num(m.trend),             // deg per minute, null for the first minute
    limit: num(m.limit), sideLimit: num(m.sideLimit),
    dual: m.dual === undefined ? null : (m.dual ? 1 : 0)   // 1 = top + bottom sensor, 0 = top only
  };

  recent.push(r);
  while (recent.length && r.t - recent[0].t > KEEP_MS) recent.shift();
  saveReading(r);
  toBrowsers({ type: 'reading', reading: r });
}

/* ----------------------------- login ------------------------------ */
const sessions = new Map();        // token -> expiry time (forgotten when the server restarts)
const failed = new Map();          // ip -> { count, until }  (slows down password guessing)

// compare two strings without leaking how many characters matched
function same(a, b) {
  const x = crypto.createHash('sha256').update(String(a)).digest();
  const y = crypto.createHash('sha256').update(String(b)).digest();
  return crypto.timingSafeEqual(x, y);
}

function readCookie(req, name) {
  const all = req.headers.cookie || '';
  for (const part of all.split(';')) {
    const [k, ...v] = part.trim().split('=');
    if (k === name) return decodeURIComponent(v.join('='));
  }
  return null;
}

function loggedIn(req) {
  const token = readCookie(req, 'sid');
  if (!token || !sessions.has(token)) return false;
  if (sessions.get(token) < Date.now()) { sessions.delete(token); return false; }
  return true;
}

/* ------------------------------ web ------------------------------- */
const app = express();
app.use(express.urlencoded({ extended: false }));

// pages anyone may open without logging in
const PUBLIC_PATHS = ['/login', '/login.html', '/style.css', '/favicon.ico'];

app.get('/login', (req, res) => {
  if (loggedIn(req)) return res.redirect('/');
  res.sendFile(path.join(__dirname, 'public', 'login.html'));
});

app.post('/login', (req, res) => {
  const ip = req.socket.remoteAddress;
  const f = failed.get(ip);
  if (f && f.until > Date.now()) return res.redirect('/login?error=locked');

  const { username = '', password = '' } = req.body;
  if (same(username, USERNAME) && same(password, PASSWORD)) {
    failed.delete(ip);
    const token = crypto.randomBytes(32).toString('hex');
    sessions.set(token, Date.now() + SESSION_HOURS * 3600000);
    res.setHeader('Set-Cookie', `sid=${token}; HttpOnly; SameSite=Strict; Path=/; Max-Age=${SESSION_HOURS * 3600}`);
    console.log(`Login OK from ${ip}`);
    return res.redirect('/');
  }

  // wrong: after 5 wrong tries, block this address for 1 minute
  const count = (f ? f.count : 0) + 1;
  failed.set(ip, { count: count >= 5 ? 0 : count, until: count >= 5 ? Date.now() + 60000 : 0 });
  console.log(`Login FAILED from ${ip}`);
  res.redirect('/login?error=' + (count >= 5 ? 'locked' : 'wrong'));
});

app.get('/logout', (req, res) => {
  const token = readCookie(req, 'sid');
  if (token) sessions.delete(token);
  res.setHeader('Set-Cookie', 'sid=; HttpOnly; SameSite=Strict; Path=/; Max-Age=0');
  res.redirect('/login');
});

// everything else needs a login
app.use((req, res, next) => {
  if (PUBLIC_PATHS.includes(req.path) || loggedIn(req)) return next();
  if (req.path.startsWith('/api/') || req.path.startsWith('/data/')) return res.sendStatus(401);
  res.redirect('/login');
});

app.get('/api/me', (req, res) => res.json({ user: USERNAME }));

// daily pattern summary, e.g. /api/summary?day=2026-10-11  (default: today)
app.get('/api/summary', (req, res) => {
  const day = /^\d{4}-\d{2}-\d{2}$/.test(req.query.day || '') ? req.query.day : dayName(new Date());
  res.json(summarizeDay(day) || { day, hours: [], insights: ['No posture data recorded on this day.'], totals: null });
});
app.use(express.static(path.join(__dirname, 'public')));

// list of saved CSV files, newest first
app.get('/api/files', (req, res) => {
  const files = fs.readdirSync(DATA_DIR)
    .filter(f => ANY_FILE.test(f))
    .sort().reverse()
    .map(f => ({ name: f, size: fs.statSync(path.join(DATA_DIR, f)).size, summary: DAY_FILE.test(f) }));
  res.json(files);
});

// download one CSV file
app.get('/data/:name', (req, res) => {
  if (!ANY_FILE.test(req.params.name)) return res.sendStatus(404);
  const file = path.join(DATA_DIR, req.params.name);
  if (!fs.existsSync(file)) return res.sendStatus(404);
  res.download(file);
});

/* --------------------------- websockets --------------------------- */
const server = http.createServer(app);
const wss = new WebSocketServer({ noServer: true });

server.on('upgrade', (req, socket, head) => {
  const url = new URL(req.url, 'http://localhost');
  const where = url.pathname;

  // the ESP32 must send the right key:  /device?key=...
  if (where === '/device' && !same(url.searchParams.get('key') || '', DEVICE_KEY)) {
    console.log('Device rejected: wrong DEVICE_KEY');
    socket.write('HTTP/1.1 401 Unauthorized\r\n\r\n'); return socket.destroy();
  }
  // browsers must be logged in
  if (where === '/ws' && !loggedIn(req)) {
    socket.write('HTTP/1.1 401 Unauthorized\r\n\r\n'); return socket.destroy();
  }
  if (where !== '/device' && where !== '/ws') return socket.destroy();
  wss.handleUpgrade(req, socket, head, ws => (where === '/device' ? onDevice(ws) : onBrowser(ws)));
});

function toBrowsers(obj) {
  const text = JSON.stringify(obj);
  for (const b of browsers) if (b.readyState === 1) b.send(text);
}
function toDevice(obj) {
  if (device && device.readyState === 1) device.send(JSON.stringify(obj));
}

function onDevice(ws) {
  if (device) device.terminate();               // only one trainer at a time
  device = ws; deviceSeen = Date.now();
  console.log('ESP32 connected');
  toBrowsers({ type: 'device', connected: true });
  toDevice({ threshold, sideThreshold });       // tell it the current limits

  ws.on('message', data => {
    deviceSeen = Date.now();
    try { handleReading(JSON.parse(data.toString())); } catch (e) { /* ignore bad lines */ }
  });
  ws.on('close', () => {
    if (device !== ws) return;
    device = null;
    console.log('ESP32 disconnected');
    toBrowsers({ type: 'device', connected: false });
  });
  ws.on('error', () => {});
}

function onBrowser(ws) {
  browsers.add(ws);
  // bring the new page up to date
  ws.send(JSON.stringify({ type: 'hello', connected: !!device, threshold, sideThreshold, readings: recent }));

  ws.on('message', data => {
    let m; try { m = JSON.parse(data.toString()); } catch (e) { return; }
    if (typeof m.threshold === 'number' && m.threshold >= 5 && m.threshold <= 60) {
      threshold = m.threshold;
      toDevice({ threshold });
      toBrowsers({ type: 'threshold', threshold, sideThreshold });   // keep other open pages in sync
    }
    if (typeof m.sideThreshold === 'number' && m.sideThreshold >= 5 && m.sideThreshold <= 60) {
      sideThreshold = m.sideThreshold;
      toDevice({ sideThreshold });
      toBrowsers({ type: 'threshold', threshold, sideThreshold });
    }
    // device commands: calibrate, vibrator on/off, silence heart-rate alarm
    if (['calibrate', 'hapticsOn', 'hapticsOff', 'snooze'].includes(m.cmd)) toDevice({ cmd: m.cmd });
  });
  ws.on('close', () => browsers.delete(ws));
  ws.on('error', () => {});
}

// An ESP32 that loses power does not say goodbye, so drop it after 5 s of silence
setInterval(() => {
  if (device && Date.now() - deviceSeen > DEVICE_TIMEOUT) device.terminate();
}, 1000);

/* ------------------------------ start ----------------------------- */
server.listen(PORT, () => {
  console.log(`\nSmart Posture Trainer server running`);
  console.log(`  Dashboard on this computer:  http://localhost:${PORT}`);
  for (const list of Object.values(os.networkInterfaces()))
    for (const a of list)
      if (a.family === 'IPv4' && !a.internal)
        console.log(`  From phone / for the ESP32:  http://${a.address}:${PORT}   <- put ${a.address} in the ESP32 sketch`);
  console.log(`  Readings are saved in:       ${DATA_DIR}`);
  console.log(`  Login:                       ${USERNAME} / (password from .env)
`);
});
