# First results: bench motor, 19 Dec 2026

Setup: HUSETOO 775 DC motor (12 V, PWM speed controller) resting on cardboard next to the breadboard. ADXL345 on the breadboard, so vibration reaches the sensor through the cardboard. No rotor rig yet. Firmware: `firmware/pumppulse_fft`.

Sample rate measured at about 3,121 Hz (nominal 3,200 Hz; the sensor's internal clock runs about 2.4% slow). 2048 samples per capture, 1.52 Hz frequency resolution.

## Noise floor (motor off)

| Axis | RMS (g) | Peak (g) | Crest | Kurtosis | Velocity (mm/s RMS) | ISO zone |
|---|---|---|---|---|---|---|
| X | 0.035 | 0.107 | 3.04 | 2.88 | 0.42 | A |
| Y | 0.036 | 0.120 | 3.35 | 3.44 | 0.34 | A |
| Z | 0.066 | 0.224 | 3.38 | 3.10 | 0.51 | A |

Kurtosis near 3 on every axis is the signature of random noise. Z is about twice as noisy as X and Y, consistent with the ADXL345 datasheet. All velocity spectrum peaks were below 0.005 g, so 0.005 g is used as the threshold for a "real" peak.

## Speed sweep (motor on)

| Speed | Axis | RMS (g) | Velocity (mm/s RMS) | Zone | Real peaks (> 0.005 g) | Interpretation |
|---|---|---|---|---|---|---|
| Slow | X | 0.063 | 0.97 | B | 22.6 Hz (0.014 g), 112.4 Hz (0.036 g), 168.6 Hz (0.033 g) | 112.4 and 168.6 Hz are 2X and 3X of a 56.2 Hz running speed (~3,370 RPM) |
| Medium | Z | 0.089 | 0.64 | A | 190.5 Hz (0.050 g) | Single peak, ambiguous: 3X of ~63.5 Hz, or a structural resonance near 190 Hz |
| Fast | Z | 0.108 | 1.27 | B | **95.8 Hz (0.095 g, 1.54 mm/s)**, 192.1 Hz (0.029 g) | 1X = 95.8 Hz (~5,750 RPM), 2X = 192.1 Hz |

## Takeaways

1. The running-speed peak moved with the speed setting (about 56 Hz to 96 Hz), so the system is tracking the machine, not noise.
2. At low speed, 1X was weak while 2X and 3X were strong, typical of a factory-balanced motor where magnetic and commutation forces dominate. An unbalance test on the rig should make 1X dominate.
3. A peak near 191 Hz appeared at two speeds. Possible structural resonance of the cardboard/breadboard mount; to investigate once the rigid rig is built.
4. Ranking peaks by acceleration surfaced only high-frequency motor buzz (670 to 1,000 Hz). Ranking by velocity brought the running-speed harmonics to the top, which is why the firmware now ranks by velocity.

## Known issues

- Tachometer reads but is not yet trustworthy: a hand-waved target gave a false 4,011 RPM from edge chatter. Fix planned: average pulse count over the whole capture.
- Sensor is not rigidly mounted to the machine yet; amplitudes are lower and noisier than on a bolted bearing housing.
