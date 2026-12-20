// PumpPulse - Step 2: high-speed capture + FFT + vibration features (ESP32 + ADXL345)
// v0.3: tachometer uses the median of all pulses per capture; adds a DATA line for the
//       Python live dashboard (tools/dashboard.py).
//
// What it does, over and over:
//   1. Captures 2048 samples of X, Y, Z at 3200 samples/second (0.64 s of data).
//   2. For each axis: removes gravity/offset, computes RMS, peak, crest factor, kurtosis.
//   3. Runs an FFT and converts the result to vibration velocity (mm/s RMS), the
//      unit refinery reliability teams use, and grades it on the ISO 20816 scale.
//   4. Lists the strongest frequencies and converts the biggest one to RPM.
// Open Tools > Serial Monitor at 115200 baud to read the report.
//
// Same wiring as the bring-up sketch:
//   ADXL345: VCC->3.3V, GND->GND, CS->D5, SCL->D18, SDA->D23, SDO->D19
//   IR (optional): VCC->3.3V, GND->GND, OUT->D4
//
// pumppulse_dsp.h must sit in the same folder as this file.

#include <SPI.h>
#include "pumppulse_dsp.h"

// Results for one axis. Defined up here, before any functions, because Arduino
// auto-generates function declarations near the top of the file and they need this type.
struct AxisResult { pp::TimeFeatures t; float vel; char zone; };

// ---------------- Settings ----------------
const int   N         = 2048;      // samples per capture (power of 2 for the FFT)
const float FS_NOM    = 3200.0f;   // ADXL345 output data rate we ask for
const float G         = 9.80665f;  // 1 g in m/s^2
const float G_PER_LSB = 0.0039f;   // full-resolution mode: 3.9 mg per count (datasheet)

const int PIN_CS = 5, PIN_SCK = 18, PIN_MISO = 19, PIN_MOSI = 23, PIN_IR = 4;

// ---------------- ADXL345 registers (datasheet) ----------------
const uint8_t REG_DEVID       = 0x00;
const uint8_t REG_BW_RATE     = 0x2C;
const uint8_t REG_POWER_CTL   = 0x2D;
const uint8_t REG_INT_SOURCE  = 0x30;
const uint8_t REG_DATA_FORMAT = 0x31;
const uint8_t REG_DATAX0      = 0x32;
const uint8_t REG_FIFO_CTL    = 0x38;
const uint8_t REG_FIFO_STATUS = 0x39;

SPISettings adxlSPI(5000000, MSBFIRST, SPI_MODE3);   // datasheet: at 3200 Hz, SPI clock must be >= 2 MHz

// ---------------- Buffers (static so they live in RAM, not the stack) ----------------
static float ax[N], ay[N], az[N];          // acceleration in m/s^2
static float re_[N], im_[N];               // FFT scratch
static float ampX[N / 2 + 1], ampY[N / 2 + 1], ampZ[N / 2 + 1];

// ---------------- IR tachometer ----------------
// Every pulse records the time since the previous one (one pulse = one revolution).
// Instead of trusting only the last gap (one glitch = a wrong reading), we keep all the gaps
// from each capture and report the MEDIAN, which ignores occasional chatter.
const int      MAX_PERIODS   = 128;
const uint32_t MIN_PERIOD_US = 4000;   // 15,000 RPM. This motor can't spin that fast at 12 V,
                                       // so a shorter gap is sensor chatter, not a revolution.
volatile uint32_t lastPulseUs = 0;
volatile uint32_t tachPeriods[MAX_PERIODS];
volatile int      tachCount = 0;
portMUX_TYPE      tachMux = portMUX_INITIALIZER_UNLOCKED;   // stops the interrupt and loop() clashing

void IRAM_ATTR onIRPulse() {
  uint32_t now = micros(), dt = now - lastPulseUs;
  if (dt < MIN_PERIOD_US) return;                // chatter: ignore it and keep the old reference time
  portENTER_CRITICAL_ISR(&tachMux);
  lastPulseUs = now;
  if (dt < 2000000UL && tachCount < MAX_PERIODS) tachPeriods[tachCount++] = dt;
  portEXIT_CRITICAL_ISR(&tachMux);
}

// Returns RPM from the median pulse gap since the last call, or 0 if there is no steady signal.
float readTachRpm(int *nPulses) {
  static uint32_t buf[MAX_PERIODS];
  portENTER_CRITICAL(&tachMux);
  int n = tachCount;
  for (int i = 0; i < n; i++) buf[i] = tachPeriods[i];
  tachCount = 0;
  uint32_t last = lastPulseUs;
  portEXIT_CRITICAL(&tachMux);
  *nPulses = n;
  if (n < 3 || (micros() - last) > 1000000UL) return 0;   // need a few pulses, and a recent one
  for (int i = 1; i < n; i++) {                            // sort the gaps (insertion sort, n is small)
    uint32_t v = buf[i]; int j = i - 1;
    while (j >= 0 && buf[j] > v) { buf[j + 1] = buf[j]; j--; }
    buf[j + 1] = v;
  }
  return 60000000.0f / buf[n / 2];                         // median gap -> RPM
}

// ---------------- SPI helpers ----------------
void writeReg(uint8_t reg, uint8_t v) {
  SPI.beginTransaction(adxlSPI); digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg & 0x3F); SPI.transfer(v);
  digitalWrite(PIN_CS, HIGH); SPI.endTransaction();
}
uint8_t readReg(uint8_t reg) {
  SPI.beginTransaction(adxlSPI); digitalWrite(PIN_CS, LOW);
  SPI.transfer(0x80 | reg); uint8_t v = SPI.transfer(0);
  digitalWrite(PIN_CS, HIGH); SPI.endTransaction();
  return v;
}
void readXYZraw(int16_t &x, int16_t &y, int16_t &z) {
  uint8_t b[6];
  SPI.beginTransaction(adxlSPI); digitalWrite(PIN_CS, LOW);
  SPI.transfer(0x80 | 0x40 | REG_DATAX0);
  for (int i = 0; i < 6; i++) b[i] = SPI.transfer(0);
  digitalWrite(PIN_CS, HIGH); SPI.endTransaction();
  x = (int16_t)((b[1] << 8) | b[0]);
  y = (int16_t)((b[3] << 8) | b[2]);
  z = (int16_t)((b[5] << 8) | b[4]);
}

// ---------------- Capture ----------------
// The ADXL345 has a 32-sample FIFO (a small queue). It takes samples on its own precise clock
// and stores them; we just empty the queue fast enough. That gives evenly spaced samples,
// which the FFT needs. Returns the MEASURED sample rate; *overrun is set if samples were lost.
float capture(bool *overrun) {
  *overrun = false;
  writeReg(REG_FIFO_CTL, 0x00);           // bypass mode: empties the FIFO
  writeReg(REG_FIFO_CTL, 0x80);           // stream mode: start queuing fresh samples
  readReg(REG_INT_SOURCE);                // clear any old overrun flag

  int i = 0;
  uint32_t t0 = 0;
  while (i < N) {
    int waiting = readReg(REG_FIFO_STATUS) & 0x3F;     // how many samples are queued
    if (waiting == 0) continue;
    if (i == 0) t0 = micros();
    // Overflow check. Skipped on the very first batch: the overrun flag is "sticky" and only
    // clears once data is read, so it is still left over from the pause between captures
    // (while we were busy doing the FFT and printing). Checking it then gives a false alarm.
    // A full queue (32 waiting) or the flag set mid-capture means samples really were lost.
    if (i > 0 && (waiting >= 32 || (readReg(REG_INT_SOURCE) & 0x01))) *overrun = true;
    for (int j = 0; j < waiting && i < N; j++, i++) {
      int16_t x, y, z;
      readXYZraw(x, y, z);
      // Datasheet rule: wait at least 5 us after reading the data registers before the next
      // FIFO read, so the next sample has time to move up. Skipping this makes the FIFO
      // fall behind, overflow, and lose samples.
      delayMicroseconds(5);
      ax[i] = x * G_PER_LSB * G;
      ay[i] = y * G_PER_LSB * G;
      az[i] = z * G_PER_LSB * G;
    }
  }
  float seconds = (micros() - t0) / 1e6f;
  // Measured rate: the chip's clock is not perfect, and frequency accuracy depends on it.
  // Sanity check: fall back to the nominal rate if the measurement looks wrong.
  float fs = (N - 1) / seconds;
  if (fs < FS_NOM * 0.8f || fs > FS_NOM * 1.2f) fs = FS_NOM;
  return fs;
}

// ---------------- Analysis + report for one axis ----------------

AxisResult analyze(float* a, float* amp, float fs) {
  AxisResult r;
  pp::removeMean(a, N);                         // drop gravity + zero-g offset
  r.t = pp::timeFeatures(a, N);                 // RMS, peak, crest, kurtosis (m/s^2)
  pp::amplitudeSpectrum(a, N, re_, im_, amp);   // FFT -> amplitude per frequency
  r.vel = pp::velocityRmsMmS(amp, N, fs);       // mm/s RMS, 10-1000 Hz
  r.zone = pp::isoZoneClassI(r.vel);
  return r;
}

void printAxis(const char* name, const AxisResult& r) {
  Serial.printf("  %s  | %7.3f | %7.3f | %5.2f | %6.2f  | %7.2f | %c\n",
                name, r.t.rms / G, r.t.peak / G, r.t.crest, r.t.kurtosis, r.vel, r.zone);
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  delay(1500);   // give the Serial Monitor time to connect so you see this message

  pinMode(PIN_CS, OUTPUT); digitalWrite(PIN_CS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  uint8_t id = readReg(REG_DEVID);
  Serial.printf("\nPumpPulse FFT. ADXL345 ID: 0x%02X (expect 0xE5)\n", id);
  if (id != 0xE5) {
    Serial.println("Sensor not found. Check wiring and solder joints.");
    while (true) delay(1000);
  }
  writeReg(REG_POWER_CTL, 0x00);     // standby while configuring
  writeReg(REG_DATA_FORMAT, 0x0B);   // full resolution, +/-16 g, 4-wire SPI
  writeReg(REG_BW_RATE, 0x0F);       // 3200 Hz
  writeReg(REG_POWER_CTL, 0x08);     // measure

  pinMode(PIN_IR, INPUT_PULLUP);   // holds the pin HIGH when the IR sensor is unplugged, so noise can't fake pulses
  attachInterrupt(digitalPinToInterrupt(PIN_IR), onIRPulse, FALLING);

  Serial.println("Sensor OK. Capturing...\n");
}

// ---------------- Main loop ----------------
uint32_t captureCount = 0;

void loop() {
  bool overrun;
  float fs = capture(&overrun);
  float df = fs / N;
  captureCount++;

  AxisResult rx = analyze(ax, ampX, fs);
  AxisResult ry = analyze(ay, ampY, fs);
  AxisResult rz = analyze(az, ampZ, fs);

  Serial.printf("==== Capture #%lu | %d samples @ %.1f Hz | resolution %.2f Hz ====\n",
                (unsigned long)captureCount, N, fs, df);
  if (overrun) Serial.println("  WARNING: FIFO overrun, some samples were lost. Treat this capture with caution.");

  // Shaft speed from the IR tachometer, if it is connected
  int nPulses;
  float rpm = readTachRpm(&nPulses);
  if (rpm > 0) {
    Serial.printf("  Tachometer: %.0f RPM = %.2f Hz (this is 1X, median of %d pulses)\n", rpm, rpm / 60.0f, nPulses);
  } else {
    Serial.println("  Tachometer: no signal");
  }

  Serial.println("  Axis |  RMS g  | Peak g  | Crest | Kurtosis | mm/s RMS | ISO zone");
  printAxis("X", rx);
  printAxis("Y", ry);
  printAxis("Z", rz);

  // Show the frequency peaks for whichever axis is vibrating the most
  const char* name = "X"; float* amp = ampX; float best = rx.vel;
  if (ry.vel > best) { name = "Y"; amp = ampY; best = ry.vel; }
  if (rz.vel > best) { name = "Z"; amp = ampZ; best = rz.vel; }

  // Rank peaks by VELOCITY, not acceleration. Acceleration naturally favors high frequencies
  // (motor buzz, electrical noise), which buries the low-frequency peaks that matter most:
  // 1X (unbalance), 2X (misalignment). Velocity = acceleration / (2*pi*f) pulls those back up.
  // re_ is free scratch space now, so we reuse it for the velocity spectrum (mm/s, zero-to-peak).
  re_[0] = 0;
  for (int k = 1; k <= N / 2; k++) {
    float f = k * df;
    re_[k] = (f >= 5.0f && f <= 1000.0f) ? amp[k] / (2.0f * (float)M_PI * f) * 1000.0f : 0.0f;
  }
  int idx[5];
  int np = pp::topPeaks(re_, N / 2 + 1, df, 5.0f, idx, 5);
  Serial.printf("  Strongest frequencies by velocity (%s axis, 5-1000 Hz):\n", name);
  float topV = np > 0 ? re_[idx[0]] : 0;
  for (int i = 0; i < np; i++) {
    if (re_[idx[i]] < 0.05f * topV) break;      // skip tiny noise peaks
    float f = pp::peakFrequency(re_, idx[i], df);
    Serial.printf("    %7.2f Hz  (%6.0f RPM if 1X)   %.3f mm/s   %.4f g\n",
                  f, f * 60.0f, re_[idx[i]], amp[idx[i]] / G);
  }

  // One machine-readable line for the Python dashboard. Humans can ignore it.
  // Holds each axis's [RMS g, peak g, crest, kurtosis, mm/s RMS] and the velocity spectrum
  // (mm/s, zero-to-peak) from 5 to 1000 Hz with all three axes combined:
  //   combined = sqrt(X^2 + Y^2 + Z^2) at each frequency.
  int k0 = (int)ceilf(5.0f / df), k1 = (int)floorf(1000.0f / df);
  if (k1 > N / 2 - 1) k1 = N / 2 - 1;
  Serial.printf("DATA {\"n\":%lu,\"fs\":%.2f,\"df\":%.5f,\"rpm\":%.1f,\"ov\":%d,",
                (unsigned long)captureCount, fs, df, rpm, overrun ? 1 : 0);
  const AxisResult* rs[3] = { &rx, &ry, &rz };
  const char* keys[3] = { "x", "y", "z" };
  for (int a = 0; a < 3; a++) {
    const AxisResult* r = rs[a];
    Serial.printf("\"%s\":[%.5f,%.5f,%.3f,%.3f,%.4f],", keys[a],
                  r->t.rms / G, r->t.peak / G, r->t.crest, r->t.kurtosis, r->vel);
  }
  Serial.printf("\"k0\":%d,\"vel\":[", k0);
  for (int k = k0; k <= k1; k++) {
    float a = sqrtf(ampX[k] * ampX[k] + ampY[k] * ampY[k] + ampZ[k] * ampZ[k]);
    Serial.printf(k < k1 ? "%.4f," : "%.4f", a / (2.0f * (float)M_PI * k * df) * 1000.0f);
  }
  Serial.println("]}");
  Serial.println();
}
