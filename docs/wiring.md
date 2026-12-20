# Wiring

Two separate power circuits. They never connect to each other.

## Motor circuit (12 V)

```
12 V supply -> barrel adapter -> speed controller INPUT (+ to +, - to -)
speed controller MOTOR terminals -> 775 motor tabs
```

Always turn the speed knob all the way down before switching on.

## Sensor circuit (ESP32, powered by USB)

### ADXL345 (GY-291), SPI

| ADXL345 | ESP32 | Purpose |
|---|---|---|
| VCC | 3.3V | Power |
| GND | GND | Ground |
| CS | GPIO 5 | Chip select |
| SCL | GPIO 18 | SPI clock |
| SDA | GPIO 23 | MOSI (ESP32 to sensor) |
| SDO | GPIO 19 | MISO (sensor to ESP32) |
| INT1, INT2 | not connected | |

### FC-51 IR sensor

| FC-51 | ESP32 |
|---|---|
| VCC | 3.3V (not 5 V) |
| GND | GND |
| OUT | GPIO 4 |
