# BMI160x

[![Version](https://img.shields.io/badge/version-2.0.0-blue.svg)](CHANGELOG.md)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)
[![Platforms](https://img.shields.io/badge/platforms-Arduino%20%7C%20ESP32%20%7C%20RP2040%20%7C%20STM32%20%7C%20Teensy-orange.svg)](#supported-platforms)

A clean, modern, **microcontroller-agnostic** Arduino & PlatformIO C++ library for the **Bosch BMI160 6-axis IMU** (accelerometer + gyroscope).

Built with a layered, zero-heap modular architecture so you only pay for what you use—whether you just want raw 16-bit register values on an Arduino Uno or full 6-DOF Madgwick quaternion orientation on an ESP32.

---

## Key Features

- **Cross-MCU Support:** Compiles cleanly on Arduino Uno/Nano/Mega (AVR), ESP32, ESP8266, RP2040, STM32, Teensy, and SAMD.
- **I2C & 4-Wire SPI:** Use 2-wire I2C (up to 400 kHz+ with auto-probe & 9-clock bus recovery) or 4-wire SPI (up to 10 MHz for high-rate loops and 3+ IMUs on one shared bus).
- **3 Clear Reading Layers:**
  1. `readRaw()` — Unprocessed signed 16-bit register integers (`ax, ay, az, gx, gy, gz`).
  2. `readSensor()` — Calibrated physical units (`g` and `deg/s` or `rad/s`) with **zero fusion overhead**.
  3. `readMotion()` — Calibrated IMU readings + Pitch, Roll, Yaw, and Hamilton unit quaternion (`qw, qx, qy, qz`).
- **Selectable Orientation Filters:** Lightweight **Complementary filter by default** (great on 8-bit Arduino MCUs) or 1-line switch to **Madgwick 6-DOF AHRS**.
- **Drift & Shock Protection:** Stationary Zero-Velocity Update (ZUPT) deadband and dynamic acceleration rejection during impacts/vibrations.
- **Zero-Overhead Modular Core:** Use the all-in-one `BMI160x` class, or include `<BMI160x_Driver.h>` directly for pure hardware reads with zero fusion footprint.
- **Hardware Reliability:** Auto-detects `0x68` and `0x69`, checks every register write, supports 9-clock stuck-I2C recovery, and guards transactions with a FreeRTOS recursive mutex automatically on ESP32.
- **Human-Readable Diagnostics:** Every read/config call returns `bool`, paired with `getLastError()` and `getErrorString()`.

---

## Supported Platforms

| Platform / Family | Status | Notes |
| :--- | :--- | :--- |
| **Arduino AVR (Uno, Nano, Mega)** | Supported | Use 3.3V power + I2C level shifter. Zero FreeRTOS dependency. |
| **ESP32 / ESP32-S2 / S3 / C3** | Supported | Native 3.3V, custom SDA/SCL `begin()`, 9-clock bus recovery, automatic FreeRTOS mutex. |
| **ESP8266** | Supported | Native 3.3V, custom SDA/SCL `begin()`. |
| **RP2040 / STM32 / Teensy / SAMD** | Supported | Standard `Wire.begin()` + `imu.begin()`. |

---

## Installation

### PlatformIO

Add to `platformio.ini`:

```ini
lib_deps =
    https://github.com/scintill-a/BMI160x.git#v2.0.0
```

### Arduino IDE

1. Download the latest release `.zip` from the **Releases** page (or **Code → Download ZIP**).
2. In Arduino IDE, go to **Sketch → Include Library → Add .ZIP Library...** and select the downloaded archive.
3. Open any starter sketch from **File → Examples → BMI160x**.

> [!TIP]
> If extracting manually into `Arduino/libraries/`, name the folder `BMI160x` (remove any `-main` or `-2.0.0` suffix) and restart the IDE.

---

## Wiring

> [!CAUTION]
> **The Bosch BMI160 is a 3.3V device (max 3.6V).** Do **not** connect VCC directly to 5V. When using 5V boards like an Arduino Uno or Nano, power the breakout from **3.3V** (or use a breakout with an onboard regulator) and use a **bidirectional I2C logic level shifter** on SDA/SCL.

### Arduino Uno / Nano (AVR)

| BMI160 Pin | Arduino Uno / Nano | Notes |
| :--- | :--- | :--- |
| **VCC** | **3.3V** | 3.3V supply only (unless module has an onboard 5V→3.3V regulator) |
| **GND** | **GND** | Common ground |
| **SDA** | **A4** *(via 3.3V level shifter)* | Hardware I2C SDA |
| **SCL** | **A5** *(via 3.3V level shifter)* | Hardware I2C SCL |
| **SA0 / SDO** | *GND (default)* or *3.3V* | `GND` = `0x68`, `3.3V` = `0x69` |

### ESP32

| BMI160 Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **VCC** | **3.3V** | Native 3.3V |
| **GND** | **GND** | Common ground |
| **SDA** | **GPIO 21** *(or any valid GPIO)* | Default ESP32 SDA |
| **SCL** | **GPIO 22** *(or any valid GPIO)* | Default ESP32 SCL |
| **SA0 / SDO** | *GND (default)* or *3.3V* | `GND` = `0x68`, `3.3V` = `0x69` |

### SPI Wiring (Optional — High-Speed / Multi-IMU)

| BMI160 Pin | Arduino Uno / Nano *(via 3.3V level shifter)* | ESP32 (VSPI) | Role |
| :--- | :--- | :--- | :--- |
| **SDA / SDI** | **D11** (MOSI) | **GPIO 23** | SPI MOSI |
| **SA0 / SDO** | **D12** (MISO) | **GPIO 19** | SPI MISO |
| **SCL / SCK** | **D13** (SCK) | **GPIO 18** | SPI Clock |
| **CSB / CS** | **D10** *(or any GPIO)* | **GPIO 5** *(or any GPIO)* | Active-LOW Chip Select |

---

## Quick Start — Choose What You Need

All snippets below compile on **both Arduino Uno and ESP32**.

### 1. Just Raw 16-bit IMU Readings (`Ax, Ay, Az, Gx, Gy, Gz`)

Fastest possible read—unscaled signed 16-bit register integers directly from `0x0C–0x17`:

```cpp
#include <Arduino.h>
#include <Wire.h>
#include <BMI160x.h>

BMI160x imu;

void setup() {
    Serial.begin(115200);
    Wire.begin();

    if (!imu.begin()) {
        Serial.println(imu.getErrorString());
        while (true) {}
    }
}

void loop() {
    BMI160x::RawData raw;
    if (imu.readRaw(raw)) {
        Serial.print(raw.ax); Serial.print(',');
        Serial.print(raw.ay); Serial.print(',');
        Serial.print(raw.az); Serial.print(',');
        Serial.print(raw.gx); Serial.print(',');
        Serial.print(raw.gy); Serial.print(',');
        Serial.println(raw.gz);
    }
    delay(20);
}
```

### 2. Calibrated Physical Accel (`g`) & Gyro (`deg/s`) — No Fusion Overhead

Applies sensitivity scaling, gyro bias subtraction, and axis remapping without running an orientation filter:

```cpp
BMI160x::SensorData s;
if (imu.readSensor(s)) {
    // s.ax, s.ay, s.az -> acceleration in g (1g ≈ 9.80665 m/s²)
    // s.gx, s.gy, s.gz -> angular velocity in deg/s (or rad/s)
}
```

### 3. Fused Orientation (Pitch, Roll, Yaw & Quaternions)

```cpp
#include <Arduino.h>
#include <Wire.h>
#include <BMI160x.h>

BMI160x imu;

void setup() {
    Serial.begin(115200);
    Wire.begin();

    if (!imu.begin()) {
        Serial.println(imu.getErrorString());
        while (true) {}
    }

    imu.setDataRate(BMI160x::OutputDataRate::HZ_100);
    imu.calibrate(200); // Keep sensor stationary
    imu.tare();         // Zero current pose to (0, 0, 0)
}

void loop() {
    BMI160x::Motion m;
    if (imu.readMotion(m)) {
        Serial.print("Pitch: "); Serial.print(m.pitch, 1);
        Serial.print(" | Roll: "); Serial.print(m.roll, 1);
        Serial.print(" | Yaw: ");  Serial.println(m.yaw, 1);
    }
    delay(10); // 100 Hz
}
```

### 4. Using 4-Wire SPI (Up to 10 MHz / Multi-IMU)

```cpp
#include <Arduino.h>
#include <SPI.h>
#include <BMI160x.h>

BMI160x imu;

void setup() {
    Serial.begin(115200);
    SPI.begin();

    // CS pin = 10 (Arduino Uno) or 5 (ESP32), 4 MHz SPI clock
    if (!imu.beginSPI(10, SPI, 4000000)) {
        Serial.println(imu.getErrorString());
        while (true) {}
    }
}
```
*(Or construct directly with `BMI160x imu(CS_PIN, SPI, 4000000);` and call `imu.begin();`.)*

### ESP32 Custom I2C Pins & 9-Clock Bus Recovery

On ESP32 / ESP8266, you can optionally pass SDA, SCL, and clock speed directly to `begin()`:

```cpp
if (!imu.begin(21, 22, 400000)) {
    Serial.println(imu.getErrorString());
}
```

---

## Switching Orientation & Hardware Filters

```cpp
// 1. Complementary Filter (Default — lightweight, ideal for Arduino Uno & ESP32)
imu.setFusionMode(BMI160x::FusionMode::COMPLEMENTARY);
imu.setComplementaryAlpha(0.98f); // Gyro trust weight [0.0 .. 1.0]

// 2. Madgwick 6-DOF Quaternion AHRS (gimbal-lock free 3D orientation)
imu.setFusionMode(BMI160x::FusionMode::MADGWICK);
imu.setMadgwickBeta(0.10f);       // Gradient-descent convergence gain (rad/s)

// 3. Shock & Stationary Drift Protection (works with both filters)
imu.setDynamicAccelRejection(true);
imu.setZUPT(true, 0.35f);         // Clamp gyro noise below 0.35 deg/s when still

// 4. On-Chip Hardware Digital Low-Pass Filter (DLPF)
imu.setDLPF(BMI160x::FilterBandwidth::OSR4); // OSR4 (4x), OSR2 (2x), or NORMAL
```

---

## API Cheat Sheet

Full hardware specifications, register tables, formulas, and method documentation are in **[docs/API_REFERENCE.md](docs/API_REFERENCE.md)**.

| Category | Key Methods |
| :--- | :--- |
| **Init** | `begin(addr=0)`, `beginSPI(cs, spi=SPI, freq=4000000)`, `begin(sda, scl, freq=400000, addr=0)` *(ESP32/ESP8266)* |
| **Read Data** | `readRaw(raw)`, `readSensor(s)`, `readMotion(m)`, `readTemperature(tempC)` |
| **Cached Getters** | `getLastSensor()`, `getLastMotion()`, `getAccelX/Y/Z()`, `getGyroX/Y/Z()`, `getPitch/Roll/Yaw()` |
| **Hardware Config** | `setAccelRange(G_2..G_16)`, `setGyroRange(DPS_125..DPS_2000)`, `setDataRate(HZ_25..HZ_1600)`, `setDLPF(OSR4/OSR2/NORMAL)`, `setAngleUnit(DEGREES/RADIANS)` |
| **Fusion Tuning** | `setFusionMode(COMPLEMENTARY/MADGWICK)`, `setComplementaryAlpha()`, `setMadgwickBeta()`, `setDynamicAccelRejection()`, `setZUPT()`, `resetOrientation()` |
| **Mount & Calibration** | `calibrate(samples=200)`, `setGyroOffsets()`, `getGyroOffsets()`, `setAxisRemap(x, y, z)`, `invertPitch/Roll/Yaw()`, `tare()`, `setTare()`, `getTare()`, `resetTare()` |
| **Diagnostics** | `getLastError()`, `getErrorString()`, `isConnected()`, `getBusType()`, `getAddress()`, `getCSPin()`, `softReset()`, `readRegister()`, `writeRegister()`, `readBurst()` |

---

## Examples

All sketches in [`examples/`](examples/) compile and run on both Arduino AVR and ESP32:

| Example | What It Demonstrates |
| :--- | :--- |
| **[01_RawReadings](examples/01_RawReadings/01_RawReadings.ino)** | Unprocessed 16-bit signed register values (`ax, ay, az, gx, gy, gz`) in CSV format. |
| **[02_AccelGyro](examples/02_AccelGyro/02_AccelGyro.ino)** | Scaled `g` and `deg/s` readings via `readSensor()` with zero fusion overhead. |
| **[03_Orientation](examples/03_Orientation/03_Orientation.ino)** | Non-blocking 100 Hz Pitch, Roll, Yaw & tare using the default Complementary filter. |
| **[04_MadgwickAHRS](examples/04_MadgwickAHRS/04_MadgwickAHRS.ino)** | Switching to Madgwick 6-DOF quaternion fusion and tuning `beta`, ZUPT, and shock rejection. |
| **[05_CalibrationAndMount](examples/05_CalibrationAndMount/05_CalibrationAndMount.ino)** | Typed `BMI160x::Axis` remapping, pitch inversion, exporting gyro offsets, and `tare()`. |
| **[06_DiagnosticsAndTemp](examples/06_DiagnosticsAndTemp/06_DiagnosticsAndTemp.ino)** | Explicit `readTemperature()`, connection checks, `getErrorString()`, and ESP32 custom I2C pins. |
| **[07_ModularDriverOnly](examples/07_ModularDriverOnly/07_ModularDriverOnly.ino)** | Using `BMI160xDriver` standalone with zero orientation-filter RAM/Flash footprint. |
| **[08_SPI_Basic](examples/08_SPI_Basic/08_SPI_Basic.ino)** | High-speed 4-wire SPI communication (up to 10 MHz) at 800 Hz ODR. |
| **[09_MultiIMU_SPI](examples/09_MultiIMU_SPI/09_MultiIMU_SPI.ino)** | Sharing a single SPI bus across multiple BMI160 sensors using separate CS pins. |

---

## Troubleshooting

| `imu.getErrorString()` Output | Likely Cause & Fix |
| :--- | :--- |
| `I2C bus stuck LOW or missing pull-ups` | Missing 2.2 kΩ–10 kΩ pull-up resistors on SDA/SCL, swapped wires, or shorted bus line. |
| `BMI160 chip ID (0xD1) not detected` | Check 3.3V power, GND, SDA/SCL pin mapping, and ensure `Wire.begin()` was called before `imu.begin()`. |
| `I2C register write failed (NACK)` / `read failed` | Loose jumper wire, excessive bus speed on long cables (try 100 kHz), or 5V logic without a level shifter. |
| `Temperature reading invalid (0x8000)` | Sensor just booted and hasn't latched its first temperature conversion yet; retry after ~20 ms. |
| `Bus mutex acquisition timed out` | *(ESP32)* Another FreeRTOS task held the I2C bus lock longer than the timeout window. |

---

## License

MIT License. See [LICENSE](LICENSE) for full terms.
