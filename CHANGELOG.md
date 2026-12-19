# Changelog

All notable changes to **BMI160x** are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

---

## [2.0.0] - 2026-12-20

Complete cross-MCU modernization, modular architecture rewrite, and clean API overhaul.

### Breaking Changes
- **Renamed library & header:** `BMI160_ESPx` -> `BMI160x` (`#include <BMI160x.h>`).
- **Scoped types:** All telemetry structs and enums now live cleanly under `BMI160x::` (e.g., `BMI160x::RawData`, `BMI160x::SensorData`, `BMI160x::Motion`, `BMI160x::AccelRange`, `BMI160x::GyroRange`, `BMI160x::Axis`, `BMI160x::Error`).
- **Explicit layered read API:** Replaced the overloaded `read()` methods with explicit, non-silent calls:
  - `readRaw(BMI160x::RawData &out)` — raw 16-bit signed register values
  - `readSensor(BMI160x::SensorData &out)` — calibrated physical accel (`g`) and gyro (`deg/s` or `rad/s`) without running fusion
  - `readMotion(BMI160x::Motion &out)` — calibrated accel/gyro + fused orientation (Pitch, Roll, Yaw, Quaternions)
  - `readTemperature(float &temp_c)` — explicit die temperature read (removed hidden 500 ms temperature reads inside `readMotion()`)
- **Default orientation filter:** Changed default `FusionMode` from `MADGWICK` to `COMPLEMENTARY` to match documentation and run smoothly on 8-bit Arduino MCUs out of the box.
- **Filter configuration method names:**
  - `setFusionAlgorithm()` -> `setFusionMode()`
  - `setFilterWeight()` -> `setComplementaryAlpha()`
  - `setDegrees(bool)` -> `setAngleUnit(BMI160x::AngleUnit::DEGREES | RADIANS)`
- **Typed axis remapping:** `setAxisRemap(int8_t, int8_t, int8_t)` replaced with strongly typed `setAxisRemap(BMI160x::Axis, BMI160x::Axis, BMI160x::Axis)`.
- **Cross-MCU `begin()`:** Universal `begin(uint8_t address = 0)` works across all Arduino-compatible MCUs after `Wire.begin()`. The pin-accepting overload `begin(int sda, int scl, uint32_t freq, uint8_t address)` is retained for ESP32 / ESP8266.

### Added
- **Cross-MCU support (`architectures=*`):** Now compiles and runs on Arduino Uno/Nano/Mega (AVR), ESP32, ESP8266, RP2040, STM32, Teensy, and SAMD via compile-time HAL (`BMI160x_Platform.h`).
- **4-Wire SPI support (up to 10 MHz):** Added SPI transport in `BMI160xBus` with `beginSPI(cs_pin, spi, freq)` and SPI constructors for high-speed loops and multi-IMU shared SPI buses (handles Bosch `0x7F` SPI wake dummy read on boot and after `softReset()`).
- **Modular architecture:** Decoupled `BMI160xBus`, `BMI160xDriver`, `BMI160xFusion`, and the top-level `BMI160x` facade. Power users can include `<BMI160x_Driver.h>` alone with zero fusion footprint.
- **Human-readable diagnostics:** Added `getErrorString()`, `getBusType()`, `getCSPin()`, and `BMI160xTypes::errorToString()`.
- **9 progressive, cross-platform examples:** Raw readings, scaled accel/gyro, Complementary orientation, Madgwick AHRS tuning, calibration & mounting, diagnostics & temperature, standalone modular driver, high-speed SPI, and multi-IMU shared SPI bus.
- **Native host unit tests (`test/test_native.cpp`)** and **GitHub Actions CI** compiling all examples on Arduino Uno and ESP32.
- **Arduino IDE syntax highlighting (`keywords.txt`)**.

### Fixed
- Replaced double-precision `sqrt`/`atan2`/`sin`/`cos`/`asin` with single-precision `sqrtf`/`atan2f`/`sinf`/`cosf`/`asinf` so ESP32 uses its hardware FPU and AVR saves Flash/CPU.
- Checked all I2C register writes inside `begin()` instead of silently ignoring configuration failures.
- Paced `calibrate()` sampling delay dynamically based on the active Output Data Rate (ODR) instead of hardcoding `delay(4)`.
- Made orientation delta-time calculation rollover-safe across 32-bit `micros()` wraparound (~71.6 minutes).
- Removed hardcoded `Serial.printf()` calls from library internals.
- Resolved documentation contradiction regarding the default fusion filter.

---

## [1.0.0] - 2026-10-31

Initial release as `BMI160_ESPx` for ESP32 with I2C bus recovery, FreeRTOS mutex locking, Complementary and Madgwick orientation filters, and stationary gyro calibration.
