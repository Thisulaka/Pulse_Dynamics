/* =====================================================================
   Smart Posture Trainer — fake neck unit, for testing without the hardware

   Run the server first (npm start), then in a second terminal:

     node simulate.js               normal: good posture, forward crouches, sideways tilts
     node simulate.js --still       sits upright and never moves (movement reminder)
     node simulate.js --drift       leans forward very slowly (slow-slouch warning)
     node simulate.js --hr          heart rate goes too high (heart-rate alarm)
     node simulate.js --no-heart    heart sensor missing
     node simulate.js --single      bottom sensor missing (single-sensor mode)
     add --fast to run the trend clock 10x faster (slow slouch is caught in seconds)

   It sends the same messages as the real firmware, follows the same rules
   (limits, hold times, early warning, trend line) and obeys the dashboard
   commands: calibrate, vibrator on/off, silence alarm, limits.
   ===================================================================== */

require('./load-env');              // reads POSTURE_KEY from .env (not committed)
const WebSocket = require('ws');

const args = process.argv.slice(2);
const KEY = process.env.POSTURE_KEY;                 // same key the server expects
if (!KEY) { console.error('Missing POSTURE_KEY. Copy .env.example to .env and fill it in.'); process.exit(1); }
const url = args.find(a => a.startsWith('ws://')) || 'ws://localhost:3000/device?key=' + encodeURIComponent(KEY);
const stayStill = args.includes('--still');
const driftMode = args.includes('--drift');
const hrHigh = args.includes('--hr');
const hasHeart = !args.includes('--no-heart');
const dual = args.includes('--single') ? 0 : 1;
const speed = args.includes('--fast') ? 10 : 1;

// same settings as the firmware
let limit = 25, sideLimit = 20;
const EARLY_WARN_RATIO = 0.7, HOLD_S = 1.5, GOOD_HOLD_S = 0.8;
const TREND_SAMPLES = 36, TREND_MIN_SAMPLES = 12, DRIFT_SLOPE = 1.5, DRIFT_RISE = 4;
const DRIFT_SHOW_S = 10, DRIFT_REPEAT_S = 120;
const HR_HIGH = 120, HR_HOLD_S = 3;

let state = 'CALIBRATING', calLeft = 2;           // starts by calibrating, like holding the button
let haptics = true, hrAlarm = false, snoozeUntil = 0;
let t = 0, creep = 0, pending = null, pendingFor = 0, abnormalFor = 0;
let trendBuf = [], trend = null, trendTimer = 0, driftAt = -1e9;
let ws = null;

function connect() {
  ws = new WebSocket(url);
  ws.on('open', () => console.log('Simulator connected to', url));
  ws.on('message', data => {
    let m; try { m = JSON.parse(data.toString()); } catch (e) { return; }
    if (typeof m.threshold === 'number') limit = m.threshold;
    if (typeof m.sideThreshold === 'number') sideLimit = m.sideThreshold;
    if (m.cmd === 'calibrate') { state = 'CALIBRATING'; calLeft = 2; trendBuf = []; trend = null; console.log('calibrating'); }
    if (m.cmd === 'hapticsOn')  { haptics = true;  console.log('vibrator ON'); }
    if (m.cmd === 'hapticsOff') { haptics = false; console.log('vibrator OFF'); }
    if (m.cmd === 'snooze') { hrAlarm = false; abnormalFor = 0; snoozeUntil = t + 300; console.log('HR alarm silenced'); }
  });
  ws.on('close', () => { console.log('Server not reachable, retrying...'); setTimeout(connect, 2000); });
  ws.on('error', () => {});
}

setInterval(() => {
  const dt = 0.2;
  t += dt;
  const noise = () => (Math.random() - 0.5) * 1.2;

  // ---- simulated body: forward lean + sideways tilt
  let fwdTarget = 4, sideTarget = 0;
  if (!stayStill && !driftMode) {
    const c = t % 40;                              // 0-15 good, 15-23 forward, 23-30 good, 30-36 sideways
    if (c > 15 && c < 23) fwdTarget = 34;
    if (c > 30 && c < 36) sideTarget = 27;
  }
  if (driftMode) { creep += 2.5 / 60 * dt * speed; if (creep > limit + 8) creep = 0; fwdTarget = 4 + creep; }
  const fwd = +(fwdTarget + Math.sin(t * 0.7) * 1.5 + noise()).toFixed(1);
  const side = +(sideTarget + Math.sin(t * 0.4) * 1.2 + noise()).toFixed(1);

  // ---- state machine (same rules as the firmware)
  if (state === 'CALIBRATING') {
    calLeft -= dt;
    if (calLeft <= 0) { state = 'GOOD'; console.log('calibration done'); }
  } else {
    const fwdBad = fwd > (state === 'FORWARD' ? limit - 10 : limit);
    const sideBad = Math.abs(side) > (state === 'SIDEWAYS' ? sideLimit - 8 : sideLimit);
    const target = fwdBad ? 'FORWARD' : sideBad ? 'SIDEWAYS' : 'GOOD';
    if (target === state) pending = null;
    else if (pending !== target) { pending = target; pendingFor = 0; }
    else if ((pendingFor += dt) >= (target === 'GOOD' ? GOOD_HOLD_S : HOLD_S)) { state = target; pending = null; }
  }
  const monitoring = ['GOOD', 'FORWARD', 'SIDEWAYS'].includes(state);
  const warn = state === 'GOOD' && (fwd > EARLY_WARN_RATIO * limit || Math.abs(side) > EARLY_WARN_RATIO * sideLimit) ? 1 : 0;

  // ---- trend line on forward lean, every 5 s (simulated)
  trendTimer += dt * speed;
  if (trendTimer >= 5) {
    trendTimer = 0;
    if (!monitoring) { trendBuf = []; trend = null; }
    else {
      trendBuf.push(fwd);
      if (trendBuf.length > TREND_SAMPLES) trendBuf.shift();
      if (trendBuf.length >= TREND_MIN_SAMPLES) {
        const n = trendBuf.length, step = 5 / 60, xMean = (n - 1) * step / 2;
        const yMean = trendBuf.reduce((a, b) => a + b, 0) / n;
        let num = 0, den = 0;
        trendBuf.forEach((y, i) => { const dx = i * step - xMean; num += dx * (y - yMean); den += dx * dx; });
        trend = +(num / den).toFixed(1);
        const rise = trendBuf[n - 1] - trendBuf[0];
        if (state === 'GOOD' && trend > DRIFT_SLOPE && rise > DRIFT_RISE && (t - driftAt) * speed > DRIFT_REPEAT_S) {
          driftAt = t; console.log('slow slouch detected: +' + trend + ' deg/min');
        }
      } else trend = null;
    }
  }
  const drift = state === 'GOOD' && (t - driftAt) < DRIFT_SHOW_S ? 1 : 0;

  // ---- heart rate + alarm
  const bpm = hasHeart ? Math.round((hrHigh ? 128 : 74) + Math.sin(t * 0.3) * 4 + noise()) : null;
  if (bpm !== null && bpm > HR_HIGH && t > snoozeUntil) { abnormalFor += dt; if (abnormalFor >= HR_HOLD_S) hrAlarm = true; }
  else { abnormalFor = 0; if (bpm === null || bpm <= HR_HIGH) hrAlarm = false; }

  const motor = (state === 'FORWARD' || state === 'SIDEWAYS') && haptics ? 1 : 0;
  const msg = {
    state, fwd: monitoring ? fwd : null, side: monitoring ? side : null, bpm,
    motor, haptics: haptics ? 1 : 0, hrAlarm: hrAlarm ? 1 : 0,
    warn, drift, trend: monitoring ? trend : null, limit, sideLimit, dual
  };
  if (ws && ws.readyState === 1) ws.send(JSON.stringify(msg));
}, 200);

connect();
