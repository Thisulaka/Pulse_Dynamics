# Pulse Dynamics: Smart Posture Monitor

A neck-mounted wearable that detects poor posture in real time and monitors heart rate. Two MPU6050 IMUs measure the angle between the neck and the upper body, and the device responds to slouching with LED, haptic and audio feedback. Readings are streamed over Wi-Fi to a web dashboard, which can also calibrate the device and adjust its limits remotely.

Built on an **ESP32-C3 Super Mini** with **PlatformIO** (Arduino framework).

## Features

- **Differential posture sensing.** Two MPU6050 sensors (neck and upper back) are each calibrated in the upright posture. Posture is computed from the difference between them, so whole-body movement such as leaning back in a chair is not mistaken for slouching.
- **Forward and sideways detection.** Forward lean and sideways tilt are tracked separately, each with its own limit and its own feedback pattern.
- **Early warning.** A gentle orange LED appears when the lean passes 70% of the limit, before any vibration.
- **Slow-slouch detection.** A trend line fitted to the last three minutes of forward lean flags posture that is gradually getting worse before it reaches the limit.
- **Escalating haptics.** Vibration patterns move from gentle to firm to urgent the longer poor posture continues.
- **Heart-rate monitoring.** A MAX30102 sensor measures heart rate; a sustained abnormal reading (below 45 or above 120 BPM for 30 s) triggers a red LED and buzzer alarm.
- **Web dashboard.** Live readings are sent over WebSocket five times per second. The dashboard can calibrate the device, enable or disable vibration, silence the heart-rate alarm and change the angle limits.
- **Non-blocking firmware.** LED effects, buzzer melodies and haptic patterns run as independent state machines, so sensing is never delayed.

## Hardware

| Component | Purpose |
|---|---|
| ESP32-C3 Super Mini | Microcontroller with Wi-Fi |
| 2 × MPU6050 | Neck sensor (I²C `0x69`, AD0 = VCC) and upper-back sensor (I²C `0x68`, AD0 = GND) |
| MAX30102 | Heart-rate sensor (I²C `0x57`) |
| WS2812 RGB LED | Status indication |
| Vibration motor | Haptic feedback (PWM-driven) |
| Buzzer | Audio feedback and alarms |
| Push button | Calibration and control (active-high) |

### Pin map

| Function | GPIO |
|---|---|
| I²C SDA / SCL | 8 / 9 |
| Push button | 5 |
| WS2812 LED | 6 |
| Buzzer | 7 |
| Vibration motor | 10 |

Both MPU6050 boards are mounted with the X-axis arrow pointing up.

## Controls and feedback

| Action / state | Response |
|---|---|
| Hold button 1 s | Beep, then calibrate (stay upright and still for 2 s) |
| Double-tap button | Disable / re-enable vibration |
| Single tap | Silence the heart-rate alarm for 5 minutes |
| Calibration complete | Green LED |
| Early warning (70% of limit) | Orange breathing LED, no vibration |
| Forward slouch | Red pulsing LED and escalating vibration |
| Sideways tilt | Fast yellow blink and short "tick" vibration |
| Slow slouch trend | Orange flash and two short beeps |
| Abnormal heart rate | Red LED and buzzer blinking together |

## Getting started

1. Install [VS Code](https://code.visualstudio.com/) with the [PlatformIO](https://platformio.org/) extension.
2. Copy `include/secrets.example.h` to `include/secrets.h` and enter your Wi-Fi details, the IP address of the computer running the dashboard server, and a device key.
3. Open this folder in PlatformIO and click **Upload**, then **Monitor** (115200 baud).
4. Hold the button for one second while sitting upright to calibrate.

Libraries (`WebSockets` by Markus Sattler and SparkFun MAX3010x) are installed automatically on the first build.

## Project structure

```
.
├── platformio.ini            Build configuration (ESP32-C3, libraries)
├── include/
│   └── secrets.example.h     Template for Wi-Fi and server settings
└── src/
    └── main.cpp              Firmware
```

## Disclaimer

Heart-rate readings from a neck-mounted optical sensor are for wellness and testing purposes only and are not a medical measurement.
