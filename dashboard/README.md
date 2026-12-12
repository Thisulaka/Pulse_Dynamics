# Pulse Dynamics Dashboard

A Node.js server and web dashboard for the posture trainer. The device sends its readings over Wi-Fi to the server, which saves them and shows them live in any browser on the same network, including a phone.

```
ESP32-C3 device  --Wi-Fi (WebSocket)-->  server.js  --->  dashboard in a browser
                                             |
                                             +--> data/YYYY-MM-DD.csv  (every reading saved)
```

## Files

| File | Purpose |
|---|---|
| `server.js` | Login, receives readings from the device, saves them, daily summaries, forwards dashboard commands to the device |
| `public/index.html`, `style.css`, `app.js` | The dashboard |
| `public/login.html` | Login page |
| `simulate.js` | Simulated device for testing without hardware |
| `load-env.js` | Loads private settings from `.env` |
| `.env.example` | Template for the login and device key |

## Setup

1. Install [Node.js](https://nodejs.org/) (version 18 or newer).
2. Copy `.env.example` to `.env` and set your own username, password and device key. The server will not start without them.
3. Install and start:
   ```bash
   cd dashboard
   npm install
   npm start
   ```
4. Open `http://localhost:3000` and log in. The server also prints the address the device should use, which goes into `SERVER_IP` in the firmware's `secrets.h`.

The `POSTURE_KEY` in `.env` must match `DEVICE_KEY` in `firmware/include/secrets.h`, otherwise the server rejects the device.

## Testing without the device

```bash
node simulate.js                  # forward crouches and sideways tilts
node simulate.js --still          # never moves (movement reminder)
node simulate.js --drift --fast   # slow-slouch warning within about 30 s
node simulate.js --hr             # heart-rate alarm
node simulate.js --single         # single-sensor mode
```

## Dashboard features

- Live forward lean and sideways tilt with posture state and limits
- Live graph of the last 60 seconds and current heart rate
- Device status: sensor mode, vibrator state, heart-rate alarm
- Remote controls: calibrate, adjust forward and sideways limits, vibrator on/off, silence the heart-rate alarm
- Session statistics, daily posture patterns by hour, and CSV downloads of saved data
- Movement reminder after 15 minutes without moving

## Alert levels

| Level | Rule | Device | Dashboard |
|---|---|---|---|
| Early warning | Lean above 70% of the forward or sideways limit | Orange breathing LED | "Getting close" |
| Slow slouch | Forward-lean trend over the last 3 minutes rising faster than 1.5°/min and by more than 4° | Orange flash and two beeps | Amber banner |
| Forward crouch | Forward lean above the limit (25°) for 1.5 s | Red LED and escalating vibration | "Forward crouch" |
| Sideways tilt | Sideways tilt above the limit (20°) for 1.5 s | Yellow blink and tick vibration | "Sideways tilt" |
| Heart-rate alarm | Heart rate outside the normal range | Red LED and buzzer | Alarm box with Silence button |
| Movement reminder | Forward lean within ±5° for 15 minutes | None | "Time to move" banner |

## Saved data

Readings are saved to `data/YYYY-MM-DD.csv` with the columns
`time, state, fwd_deg, side_deg, heart_bpm, vibrating, vibrator_on, hr_alarm, fwd_limit_deg, side_limit_deg, early_warning, drift_warning, trend_deg_per_min`.

The `data/` folder and `.env` are excluded from the repository by `.gitignore`.
