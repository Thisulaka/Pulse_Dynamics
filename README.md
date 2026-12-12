# Pulse Dynamics: Wearable Posture Trainer with Biofeedback

A wearable device that monitors spinal posture in real time and gives haptic, visual and audio feedback when poor posture is sustained. Two MPU6050 IMUs measure the relative angle between the upper (thoracic) and lower (lumbar) back, a MAX30102 sensor tracks heart rate, and live data is streamed over Wi-Fi to a web dashboard.

Developed by Team Pulse Dynamics for the BM2210 Biomedical Device Design module, Department of Electronic and Telecommunication Engineering, University of Moratuwa.

![Pulse Dynamics main unit and removable lower-back sensor](docs/images/03-final-product/device-with-lower-sensor-front.jpg)

## Overview

People who sit for long periods are often unaware of the strain poor posture places on their spine until it causes pain. Pulse Dynamics gives immediate, gentle feedback so the user can correct their posture as it happens.

The main unit sits behind the neck on a 3D-printed neck strap. A second sensor module is placed on the lower back and connects through a magnetic connector. Measuring the **difference** between the two sensors separates real changes in back posture from whole-body movements such as leaning back in a chair or bending at the hips. The lower sensor can be detached for comfort, in which case the device runs in single-sensor mode using only the upper unit.

## Features

| Feature | Description |
|---|---|
| Dual-IMU posture sensing | Forward lean and sideways tilt computed as the difference between the thoracic and lumbar sensors |
| Single-sensor mode | Detected automatically at start-up when the lower sensor is not connected |
| Personalised calibration | Hold the button for 1 s in an upright posture; 200 stable samples set the reference angles |
| Early warning | Gentle orange LED when the lean passes 70% of the limit, before any vibration |
| Slow-slouch detection | Linear trend over the last three minutes flags gradually worsening posture |
| Escalating haptics | Vibration patterns move from gentle to firm to urgent the longer poor posture lasts; sideways tilt has its own pattern |
| Motion rejection | Posture decisions are paused during fast movement (above 80°/s) to avoid false alerts |
| Heart-rate monitoring | MAX30102 average heart rate, with an alarm for sustained abnormal readings (below 45 or above 120 BPM for 30 s) |
| Web dashboard | Live angles, heart rate, sensor mode and alert state; remote calibration, vibration on/off and adjustable limits |

## Hardware

| Component | Part | Purpose |
|---|---|---|
| Microcontroller | ESP32-C3 Super Mini | Processing and Wi-Fi |
| IMUs | 2 × MPU6050 | Upper sensor at I²C `0x69` (AD0 = VCC), lower sensor at `0x68` (AD0 = GND) |
| PPG sensor | MAX30102 (I²C `0x57`) | Heart rate |
| Haptic actuator | 1027 coin vibration motor | Silent posture alerts |
| Motor driver | 2N3904 transistor + 1N4148 flyback diode | Drives the motor from a GPIO pin |
| Buzzer | MLT-8530 | Audio alerts |
| Status LED | WS2812 RGB LED | Posture and system status |
| Regulator | AMS1117-3.3 | 3.3 V supply |
| Battery | 3.7 V 900 mAh Li-Po | About 14 hours estimated runtime at 64 mA average |

### Pin map (ESP32-C3)

| Function | GPIO |
|---|---|
| I²C SDA / SCL | 8 / 9 |
| Push button (active-high) | 5 |
| WS2812 LED | 6 |
| Buzzer | 7 |
| Vibration motor | 10 |

### Posture detection parameters

| Parameter | Value |
|---|---|
| Forward warning / recovery threshold | 25° / 15° |
| Sideways warning / recovery threshold | 20° / 12° |
| Confirmation delay | 1.5 s |
| Early warning | 70% of the limit |
| IMU sampling rate | 100 Hz |
| Accelerometer low-pass filter | α = 0.08 |

## Design

The PCB was designed in Altium Designer using mostly SMD components to keep the unit small, and the enclosure and neck strap were modelled in SolidWorks and 3D printed.

<p align="center">
  <img src="docs/images/01-design/pcb-3d-render-top.jpg" width="32%" alt="PCB 3D render">
  <img src="docs/images/01-design/enclosure-cad-isometric.jpg" width="32%" alt="Enclosure CAD model">
  <img src="docs/images/02-prototype/assembled-pcb-top.jpg" width="32%" alt="Assembled PCB">
</p>

## Final Product

<p align="center">
  <img src="docs/images/03-final-product/worn-neck-unit.jpg" width="32%" alt="Main unit worn behind the neck">
  <img src="docs/images/03-final-product/worn-lower-back-sensor.jpg" width="32%" alt="Lower-back sensor">
  <img src="docs/images/03-final-product/magnetic-connector.jpg" width="32%" alt="Magnetic connector">
</p>

## Web Dashboard

The dashboard in [`dashboard/`](dashboard/) is a Node.js server with a browser front end. The device streams readings to it over Wi-Fi five times per second. It shows live posture angles, heart rate, sensor mode and alert state, sends commands back to the device (calibrate, limits, vibrator on/off, silence alarm), and saves every reading to daily CSV files with session statistics and hourly posture patterns. See the [dashboard README](dashboard/README.md) for setup.

<p align="center">
  <img src="docs/images/04-dashboard/forward-crouch-alert.jpg" width="48%" alt="Dashboard showing a forward crouch alert">
  <img src="docs/images/04-dashboard/daily-patterns.jpg" width="48%" alt="Dashboard daily posture patterns">
</p>

## Controls and Feedback

| Action / state | Response |
|---|---|
| Hold button 1 s | Beep, then calibrate (stay upright and still for 2 s) |
| Double-tap button | Disable / re-enable vibration |
| Single tap | Silence the heart-rate alarm for 5 minutes |
| Calibration complete | Green LED |
| Early warning | Orange breathing LED, no vibration |
| Forward slouch | Red pulsing LED and escalating vibration |
| Sideways tilt | Fast yellow blink and short "tick" vibration |
| Slow-slouch trend | Orange flash and two short beeps |
| Abnormal heart rate | Red LED and buzzer blinking together |

## Getting Started

1. Install [VS Code](https://code.visualstudio.com/) with the [PlatformIO](https://platformio.org/) extension.
2. Copy `firmware/include/secrets.example.h` to `firmware/include/secrets.h` and enter your Wi-Fi details, the IP address of the computer running the dashboard server, and a device key.
3. Open the `firmware/` folder in PlatformIO and click **Upload**, then **Monitor** (115200 baud).
4. Hold the button for one second while sitting upright to calibrate.

Libraries (`WebSockets` by Markus Sattler and SparkFun MAX3010x) are installed automatically on the first build.

To run the dashboard:

```bash
cd dashboard
cp .env.example .env    # set your username, password and device key
npm install
npm start               # then open http://localhost:3000
```

The `POSTURE_KEY` in `dashboard/.env` must match `DEVICE_KEY` in `firmware/include/secrets.h`.

## Repository Structure

```
.
├── README.md
├── dashboard/                      Node.js server and web dashboard
├── firmware/                       ESP32-C3 firmware (PlatformIO)
│   ├── platformio.ini
│   ├── include/secrets.example.h   Template for Wi-Fi and server settings
│   └── src/main.cpp
└── docs/
    ├── Pulse-Dynamics-Final-Report.pdf
    └── images/
        ├── 01-design/              PCB and enclosure CAD
        ├── 02-prototype/           Prototype builds
        ├── 03-final-product/       Finished device
        └── 04-dashboard/           Web dashboard screenshots
```

## Limitations and Future Work

- Accelerometer-based angles are less accurate while walking; better sensor fusion would improve this.
- Heart-rate readings from the neck vary with sensor contact and movement.
- No battery-level indication yet; a battery monitor and low-battery warning are planned.
- A smaller PCB using bare sensor chips, a mobile app and lower-power operation are planned next steps.

The full design, test results and regulatory discussion are in the [final report](docs/Pulse-Dynamics-Final-Report.pdf).

## Team Pulse Dynamics

- Gunaweera T.H.
- Pavithan S.
- Sokkanathan K.
- Liyanaarachchi L.A.L.V.

## Disclaimer

This is a student project intended for general wellness and posture awareness. Heart-rate readings are not a medical measurement, and the device is not intended for diagnosis or treatment.
