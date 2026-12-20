// PumpPulse - Step 1 bring-up sketch (ESP32)
// Purpose: prove the ADXL345 accelerometer (SPI) and the IR tachometer both work.
// How to use: upload, then open Tools > Serial Monitor at 115200 baud.
//   - First line should say the device ID is 0xE5 (that means the sensor is wired right).
//   - Then switch to Tools > Serial Plotter to watch live vibration lines.
//
// Wiring (ADXL345 GY-291, SPI):        Wiring (IR sensor FC-51):
//   VCC -> 3.3V                           VCC -> 3.3V   (NOT 5V)
//   GND -> GND                            GND -> GND
//   CS  -> GPIO 5                         OUT -> GPIO 4
//   SCL -> GPIO 18  (SPI clock)
//   SDA -> GPIO 23  (data ESP32 -> sensor, "MOSI")
//   SDO -> GPIO 19  (data sensor -> ESP32, "MISO")
//   INT1, INT2 -> not connected
//
// The motor runs off the separate 12 V supply + speed controller.
// Never connect the 12 V side to the ESP32. The ESP32 is powered by USB only.

#include <SPI.h>

const int PIN_CS  = 5;   // ADXL345 chip select
const int PIN_SCK = 18;
const int PIN_MISO = 19;
const int PIN_MOSI = 23;
const int PIN_IR  = 4;   // IR sensor OUT

// ADXL345 register addresses (from the Analog Devices datasheet)
const uint8_t REG_DEVID       = 0x00;  // should always read 0xE5
const uint8_t REG_BW_RATE     = 0x2C;  // output data rate
const uint8_t REG_POWER_CTL   = 0x2D;  // turns measuring on
const uint8_t REG_DATA_FORMAT = 0x31;  // range and resolution
const uint8_t REG_DATAX0      = 0x32;  // first of 6 bytes: X0 X1 Y0 Y1 Z0 Z1

// In full-resolution mode each count is 3.9 milli-g (datasheet), so 0.0039 g per count.
const float G_PER_LSB = 0.0039f;

// ADXL345 talks SPI "mode 3" and allows up to 5 MHz.
SPISettings adxlSPI(5000000, MSBFIRST, SPI_MODE3);

// ---------------- IR tachometer ----------------
// Each time the white tape passes, the sensor output drops LOW and this function runs.
// We record the time between pulses; one pulse per revolution, so
//   RPM = 60 seconds / (time per revolution)
volatile uint32_t lastPulseUs = 0;
volatile uint32_t periodUs = 0;

void IRAM_ATTR onIRPulse() {
  uint32_t now = micros();
  uint32_t dt = now - lastPulseUs;
  if (dt > 2000) {      // ignore bounces under 2 ms apart (that would be over 30,000 RPM)
    periodUs = dt;
    lastPulseUs = now;
  }
}

// ---------------- ADXL345 SPI helpers ----------------
void writeReg(uint8_t reg, uint8_t value) {
  SPI.beginTransaction(adxlSPI);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg & 0x3F);          // top bit 0 means "write"
  SPI.transfer(value);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

uint8_t readReg(uint8_t reg) {
  SPI.beginTransaction(adxlSPI);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(0x80 | reg);          // top bit 1 means "read"
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  return v;
}

void readXYZ(int16_t &x, int16_t &y, int16_t &z) {
  uint8_t b[6];
  SPI.beginTransaction(adxlSPI);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(0x80 | 0x40 | REG_DATAX0);   // read + "multi-byte" bit, starting at X0
  for (int i = 0; i < 6; i++) b[i] = SPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  // Each axis is 2 bytes, low byte first.
  x = (int16_t)((b[1] << 8) | b[0]);
  y = (int16_t)((b[3] << 8) | b[2]);
  z = (int16_t)((b[5] << 8) | b[4]);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  uint8_t id = readReg(REG_DEVID);
  Serial.printf("ADXL345 device ID: 0x%02X (expect 0xE5)\n", id);
  if (id != 0xE5) {
    Serial.println("Sensor not found. Check wiring: CS->5, SCL->18, SDO->19, SDA->23, VCC->3.3V, GND->GND, and your solder joints.");
    while (true) delay(1000);
  }

  writeReg(REG_DATA_FORMAT, 0x0B);  // full resolution, +/-16 g range
  writeReg(REG_BW_RATE, 0x0F);      // 3200 samples per second
  writeReg(REG_POWER_CTL, 0x08);    // start measuring

  pinMode(PIN_IR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IR), onIRPulse, FALLING);

  Serial.println("Sensor OK. Open Tools > Serial Plotter.");
}

void loop() {
  int16_t x, y, z;
  readXYZ(x, y, z);

  float rpm = 0;
  uint32_t p = periodUs;
  if (p > 0 && (micros() - lastPulseUs) < 1000000UL) {  // no pulse for 1 s = stopped
    rpm = 60000000.0f / p;   // 60 s x 1,000,000 us per s, divided by microseconds per rev
  }

  // "label:value" format makes the Serial Plotter draw named lines.
  // RPM is divided by 1000 so it fits on the same scale as the g values.
  Serial.printf("x_g:%.3f,y_g:%.3f,z_g:%.3f,kRPM:%.2f\n",
                x * G_PER_LSB, y * G_PER_LSB, z * G_PER_LSB, rpm / 1000.0f);

  delay(20);  // ~50 lines per second: slow on purpose for checking.
              // The fast 3,200 Hz capture for the FFT comes in the next sketch.
}
