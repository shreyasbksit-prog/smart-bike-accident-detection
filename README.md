# Smart Bike Accident Detection & Automatic Emergency Response

An ESP32-based system that detects a bike crash with an MPU6050 accelerometer, gives the rider a 20-second window to cancel, and then sends an SMS with a Google Maps location link and places a voice call to an emergency contact over a 4G (A7670C) modem.

## Hardware

| Component | Purpose |
|---|---|
| ESP32 Dev Module (WROOM-32) | Main controller |
| MPU6050 | Accelerometer / gyroscope for impact and tilt detection |
| NEO-6M GPS | Location (latitude / longitude) |
| A7670C 4G module + SIM + LTE antenna | SMS and voice call |
| Active buzzer | Alert sound during cancel window |
| Push button | Rider cancels a false alarm |
| 5V / 2A supply | Dedicated power for the A7670C |

## Wiring

Open [`wiring_diagram.html`](wiring_diagram.html) in a browser for the full diagram.

| Module | Module pin | ESP32 pin |
|---|---|---|
| MPU6050 | VCC / GND | 3V3 / GND |
| MPU6050 | SDA / SCL | GPIO 21 / GPIO 22 |
| NEO-6M GPS | VCC / GND | 3V3 (or 5V) / GND |
| NEO-6M GPS | TX → | GPIO 16 (RX2) |
| NEO-6M GPS | RX ← | GPIO 17 (TX2) |
| A7670C | TXD → | GPIO 26 (RX1) |
| A7670C | RXD ← | GPIO 27 (TX1) |
| A7670C | VCC / GND | External 5V 2A supply / GND |
| Buzzer | + / − | GPIO 25 / GND |
| Push button | Leg 1 / Leg 2 | GPIO 14 / GND (internal pull-up) |

**All grounds must be common** (ESP32, modules and the external 5V supply). TX/RX lines are crossed (module TX → ESP32 RX).

## How it works

1. **Calibration** – at power-on the bike must be upright and still; the "upright" gravity direction is recorded.
2. **Impact** – acceleration magnitude above `IMPACT_G` (3 g), sampled at 100 Hz.
3. **Confirmation** – the peak over the next 300 ms is tracked, then after `SETTLE_MS` the tilt from upright is measured. A crash is confirmed if tilt > `TILT_DEG` (55°) or peak > `SEVERE_G` (8 g); otherwise it is treated as a bump/pothole.
4. **Cancel window** – buzzer beeps for 20 s (faster in the last 5 s). Pressing the button cancels.
5. **Alert** – SMS with `https://maps.google.com/?q=<lat>,<lng>` (3 retries), then a voice call that rings for 25 s, then a 60 s cooldown.

## Setup

1. Install the **ESP32** board package in Arduino IDE and select **ESP32 Dev Module**.
2. Install the **TinyGPSPlus** library (Mikal Hart) from Library Manager.
3. In `bike_accident_detection/`, copy `secrets.example.h` to `secrets.h` and set `EMERGENCY_NUMBER` (with country code, e.g. `+91...`).
4. Upload `bike_accident_detection/bike_accident_detection.ino` and open the Serial Monitor at **115200** baud.

## Serial commands

| Key | Action |
|---|---|
| `t` | Simulate a crash (runs the full cancel → SMS → call sequence) |
| `c` | Recalibrate upright position |
| `s` | Print acceleration, tilt, GPS location and network status |
| `d` | Re-run the hardware self-test |

## Start-up self-test

On every boot the sketch checks each component and prints a report, for example:

```
================ HARDWARE SELF-TEST ================
[ OK ] MPU6050      WHO_AM_I=0x68, at rest 1.00 g
[ OK ] NEO-6M GPS   receiving NMEA data, location ...
[ OK ] A7670C modem responding on UART
[ OK ] SIM card     ready
[ OK ] Network      registered, operator ..., signal CSQ=18 (good)
[ OK ] Button       released
----------------------------------------------------
Crash detection : READY
SMS / call      : READY
====================================================
```

Any `[FAIL]` line names the wiring to check. Set `DIAG_DETAILED = false` to hide the I2C scan and raw GPS details.

## Tunable settings

All in the `USER SETTINGS` block at the top of the sketch: `IMPACT_G`, `SEVERE_G`, `TILT_DEG`, `SETTLE_MS`, `CANCEL_WINDOW_MS`, `COOLDOWN_MS`, `GPS_FIX_WAIT_MS`, `PLACE_CALL`, `CALL_RING_MS`.

## Project structure

```
.
├── bike_accident_detection/
│   ├── bike_accident_detection.ino   # main sketch
│   └── secrets.example.h             # template for secrets.h (not committed)
├── wiring_diagram.html               # wiring diagram + pin table
└── README.md
```
