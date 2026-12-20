# PumpPulse

**Low-cost continuous vibration monitoring and fault detection for rotating equipment.**

Most medium-criticality pumps and motors in refineries are checked only on a periodic, route-based schedule (often monthly), so a developing fault can go unnoticed for weeks. Permanent online monitoring exists, but it is usually reserved for critical machines because of cost. PumpPulse explores how much of that capability a commodity sensor and an open-source software stack can deliver.

> **Status: in progress.** Sensor, on-board FFT, and vibration features working on a bench motor. Rotor test rig (v2) being built.

![PumpPulse live dashboard with the bench motor running: 1.29 mm/s RMS, ISO zone B, dominant peak at 94.6 Hz](docs/images/dashboard.jpg)

*Live dashboard with the bench motor running: overall velocity, ISO 20816 zone, running speed from the spectrum, and impact indicators.*

## What it does

- Samples a 3-axis MEMS accelerometer (ADXL345) over SPI at about 3.2 kHz on an ESP32, using the sensor's FIFO for evenly spaced samples
- Computes time-domain features per axis: RMS, peak, crest factor, kurtosis
- Runs an FFT on the board (Hann window, 2048 points, ~1.5 Hz resolution)
- Converts to vibration velocity in mm/s RMS (10 to 1000 Hz) and grades it against ISO 20816 severity zones
- Ranks spectral peaks by velocity and converts them to RPM to match running-speed harmonics (1X, 2X, 3X)
- Reads shaft speed from an IR tachometer (median of every pulse per capture, so sensor chatter can't fake a reading)
- Streams each capture to a **live Python dashboard**: velocity spectrum with 1X/2X/3X markers, per-axis trend against ISO zones, and a status panel, with every capture logged to CSV

## First results

On a bench motor (details in [`data/2026-12-19_first_results.md`](data/2026-12-19_first_results.md)):

- Noise floor with the motor off: about 0.3 to 0.5 mm/s (ISO zone A), kurtosis about 3 (random noise)
- Speed sweep: the running-speed peak tracked the speed setting from about 56 Hz to 96 Hz, with clear 2X and 3X harmonics
- At the fastest setting: 1X at 95.8 Hz (~5,750 RPM) at 1.54 mm/s, 2X at 192 Hz

## Live dashboard

```
pip install -r tools/requirements.txt
python tools/dashboard.py --port COM7     # live from the ESP32 (close the Arduino Serial Monitor first)
python tools/dashboard.py --demo          # simulated data, no hardware needed
```

The dashboard opens in your browser at `http://localhost:8050`: overall velocity, ISO zone, shaft speed, impact indicators (crest factor, kurtosis), a live velocity spectrum with 1X to 4X markers, per-axis trends against the ISO zones, and an event log. A zone change is only confirmed after 3 captures in a row, so a single bump doesn't raise an alarm. Every capture is saved to `data/sessions/session_<date>_<time>.csv`.

## Fault signatures it targets

| Fault | How it is induced on the test rig | Spectral signature |
|---|---|---|
| Unbalance | Washer bolted to the disc | Dominant peak at 1X running speed |
| Misalignment | Shim under one bearing | Strong 2X peak, high axial vibration |
| Looseness | Loosened mounting bolt | Many harmonics, rising crest factor and kurtosis |

## Hardware

<p align="center"><img src="docs/images/setup.jpg" width="380" alt="Prototype: ESP32 and ADXL345 vibration sensor on a breadboard resting on the 775 DC test motor, with the IR tachometer on the right edge"></p>
<p align="center"><em>Current prototype: ESP32 and ADXL345 on a breadboard resting on the test motor.</em></p>


| Part | Role |
|---|---|
| ESP32 dev board | Data acquisition and on-board signal processing |
| ADXL345 (GY-291) | Vibration sensor, SPI |
| FC-51 IR reflective sensor | Once-per-revolution tachometer |
| 775 DC motor, 12 V | Driver |
| PWM speed controller + 12 V supply | Motor speed control |
| Rotor test rig: shaft on KP08 pillow-block bearings, overhung disc, flexible coupling | Simulates an overhung process pump (in progress) |

## Repository layout

```
firmware/
  pumppulse_bringup/   Step 1: verify the sensor and tachometer (Serial Plotter)
  pumppulse_fft/       Step 2: high-rate capture, FFT, features, ISO zones, dashboard data
    pumppulse_dsp.h    Signal processing (tested on a PC against known signals)
tools/
  dashboard.py         Reads the ESP32, logs to CSV, serves the dashboard
  web/index.html       Dashboard page (Chart.js, bundled so it works offline)
  requirements.txt
docs/
  wiring.md            Pin-by-pin wiring
data/
  2026-12-19_first_results.md
```

## Roadmap

- [x] Sensor and tachometer bring-up
- [x] High-rate capture and on-board FFT
- [x] Features, ISO 20816 velocity, noise-floor baseline
- [x] Speed sweep on bench motor
- [x] Tachometer averaging (robust RPM)
- [x] Python live dashboard and CSV logging
- [ ] Rotor rig (SolidWorks design, build)
- [ ] Unbalance, misalignment and looseness tests
- [ ] Baseline-driven automatic fault alerts

## Limitations and path to industrial use

A MEMS accelerometer has more noise and less bandwidth than an industrial piezoelectric sensor, so early bearing-defect detection is out of scope. A field version would also need hazardous-area certification (Class I, Division 2), stud mounting, reliable wireless in a steel-dense plant, and secure data handling.
