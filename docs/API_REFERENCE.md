# BMI160x v2.0.0 — Technical & API Reference

Complete hardware specification guide for the **Bosch BMI160 6-axis IMU** paired with the full API reference for the **BMI160x** cross-MCU C++ library.

---

## Table of Contents

1. [Bosch BMI160 Hardware Reference](#1-bosch-bmi160-hardware-reference)
   - [Electrical & I2C Specifications](#electrical--i2c-specifications)
   - [Register Map Used by BMI160x](#register-map-used-by-bmi160x)
   - [Sensitivity & Scaling Tables](#sensitivity--scaling-tables)
   - [Output Data Rate (ODR) & DLPF Bandwidth](#output-data-rate-odr--dlpf-bandwidth)
   - [Power-Up Sequence & Settling Delays](#power-up-sequence--settling-delays)
   - [Die Temperature Formula](#die-temperature-formula)
   - [Coordinate System & Conventions](#coordinate-system--conventions)
2. [Library Architecture & Data Pipeline](#2-library-architecture--data-pipeline)
3. [Data Structures & Enumerations](#3-data-structures--enumerations)
4. [Top-Level Facade API (`BMI160x`)](#4-top-level-facade-api-bmi160x)
   - [Initialization](#initialization)
   - [Layered Data Acquisition](#layered-data-acquisition)
   - [Cached Accessors](#cached-accessors)
   - [Sensor Configuration](#sensor-configuration)
   - [Orientation Filter Selection & Tuning](#orientation-filter-selection--tuning)
   - [Mounting, Sign Inversion & Tare](#mounting-sign-inversion--tare)
   - [Stationary Gyro Calibration](#stationary-gyro-calibration)
   - [Diagnostics & Low-Level Register Access](#diagnostics--low-level-register-access)
5. [Standalone Modular APIs](#5-standalone-modular-apis)
   - [`BMI160xDriver` (Hardware Only)](#bmi160xdriver-hardware-only)
   - [`BMI160xFusion` (Pure Math Orientation Engine)](#bmi160xfusion-pure-math-orientation-engine)
   - [`BMI160xBus` (I2C Transport & Bus Recovery)](#bmi160xbus-i2c-transport--bus-recovery)
6. [Engineering Recipes & Best Practices](#6-engineering-recipes--best-practices)

---

## 1. Bosch BMI160 Hardware Reference

### Electrical, I2C & SPI Specifications

| Parameter | Value / Range | Notes |
| :--- | :--- | :--- |
| **Supply Voltage (VDD / VDDIO)** | 1.71 V – 3.6 V (typical **3.3 V**) | **Not 5V tolerant.** Use a level shifter on 5V Arduino boards. |
| **7-bit I2C Address** | `0x68` (SDO/SA0 = GND) or `0x69` (SDO/SA0 = VDDIO) | Auto-probed in order `0x68` → `0x69` when `address = 0`. |
| **I2C Clock Speed** | Standard 100 kHz / Fast 400 kHz (up to 1 MHz) | Boot handshake runs at 100 kHz on ESP32 before stepping up to target speed. |
| **4-Wire SPI Mode & Speed** | `SPI_MODE0` (or `MODE3`), MSB first, up to **10 MHz** | Uses `reg \| 0x80` for reads and `reg & 0x7F` for writes; requires dummy read of `0x7F` on boot and after soft reset to enter SPI mode. |
| **Chip ID (`REG_CHIP_ID`, `0x00`)** | `0xD1` | Verified during `begin()` and `isConnected()`. |
| **Data Format** | Signed 16-bit two's complement, Little-Endian | Low byte at lower address (`LSB` first, `MSB` second). |
| **Atomic 6-Axis Burst** | 12 bytes starting at `0x0C` (`0x0C`–`0x17`) | Hardware shadow registers guarantee coherent gyro + accel snapshots when read in a single burst. |

### Register Map Used by BMI160x

Defined in [`src/BMI160x_Registers.h`](../src/BMI160x_Registers.h):

| Address | Constant | Access | Description |
| :--- | :--- | :---: | :--- |
| `0x00` | `REG_CHIP_ID` | R | Chip identification register (returns `0xD1`). |
| `0x02` | `REG_ERR_REG` | R | Hardware error flags. |
| `0x03` | `REG_PMU_STATUS` | R | Active power mode status for accel, gyro, and mag interface. |
| `0x0C`–`0x11` | `REG_DATA_GYRO` | R | 6-byte gyroscope data (`GX_L, GX_H, GY_L, GY_H, GZ_L, GZ_H`). |
| `0x12`–`0x17` | `REG_DATA_ACCEL` | R | 6-byte accelerometer data (`AX_L, AX_H, AY_L, AY_H, AZ_L, AZ_H`). |
| `0x1B` | `REG_STATUS` | R | Data-ready flags (`drdy_acc`, `drdy_gyr`). |
| `0x20`–`0x21` | `REG_TEMP_L` / `H` | R | Signed 16-bit silicon die temperature (`0x8000` = invalid). |
| `0x40` | `REG_ACC_CONF` | R/W | Accelerometer ODR `[3:0]` and DLPF bandwidth `[6:4]`. |
| `0x41` | `REG_ACC_RANGE` | R/W | Accelerometer full-scale range selector. |
| `0x42` | `REG_GYR_CONF` | R/W | Gyroscope ODR `[3:0]` and DLPF bandwidth `[5:4]`. |
| `0x43` | `REG_GYR_RANGE` | R/W | Gyroscope full-scale range selector. |
| `0x7E` | `REG_CMD` | W | Command register (`0xB6` soft reset, `0x11` accel normal, `0x15` gyro normal). |
| `0x7F` | `REG_SPI_WAKE_DUMMY` | R | Dummy read target used to generate a CSB rising edge and switch the silicon into SPI mode. |

### Sensitivity & Scaling Tables

#### Accelerometer (`REG_ACC_RANGE`, `0x41`)

| Enum (`AccelRange`) | Register Value | Full-Scale Range | Sensitivity (`LSB/g`) | Resolution (`mg/LSB`) |
| :--- | :---: | :---: | :---: | :---: |
| `AccelRange::G_2` *(default)* | `0x03` | ±2 g | `16384.0` | 0.061 mg |
| `AccelRange::G_4` | `0x05` | ±4 g | `8192.0` | 0.122 mg |
| `AccelRange::G_8` | `0x08` | ±8 g | `4096.0` | 0.244 mg |
| `AccelRange::G_16` | `0x0C` | ±16 g | `2048.0` | 0.488 mg |

```text
accel_g = (float)raw_int16 / accel_scale
```

#### Gyroscope (`REG_GYR_RANGE`, `0x43`)

| Enum (`GyroRange`) | Register Value | Full-Scale Range | Sensitivity (`LSB/(deg/s)`) | Resolution (`mdps/LSB`) |
| :--- | :---: | :---: | :---: | :---: |
| `GyroRange::DPS_125` | `0x04` | ±125 deg/s | `262.4` | 3.81 mdps |
| `GyroRange::DPS_250` *(default)* | `0x03` | ±250 deg/s | `131.2` | 7.62 mdps |
| `GyroRange::DPS_500` | `0x02` | ±500 deg/s | `65.6` | 15.24 mdps |
| `GyroRange::DPS_1000` | `0x01` | ±1000 deg/s | `32.8` | 30.49 mdps |
| `GyroRange::DPS_2000` | `0x00` | ±2000 deg/s | `16.4` | 60.98 mdps |

```text
gyro_dps = ((float)raw_int16 / gyro_scale) - bias_dps
```

### Output Data Rate (ODR) & DLPF Bandwidth

Both `REG_ACC_CONF` (`0x40`) and `REG_GYR_CONF` (`0x42`) encode `odr_code | bandwidth_code`:

| `OutputDataRate` | Code (`[3:0]`) | Sample Period |
| :--- | :---: | :---: |
| `HZ_25` | `0x06` | 40.0 ms |
| `HZ_50` | `0x07` | 20.0 ms |
| `HZ_100` *(default)* | `0x08` | 10.0 ms |
| `HZ_200` | `0x09` | 5.0 ms |
| `HZ_400` | `0x0A` | 2.5 ms |
| `HZ_800` | `0x0B` | 1.25 ms |
| `HZ_1600` | `0x0C` | 0.625 ms |

| `FilterBandwidth` | Code (`[6:4]`) | Behavior |
| :--- | :---: | :--- |
| `OSR4` *(default)* | `0x00` | 4× internal oversampling — strongest high-frequency vibration rejection. |
| `OSR2` | `0x10` | 2× internal oversampling — balanced latency vs. noise suppression. |
| `NORMAL` | `0x20` | Standard filter mode — widest passband and lowest phase delay. |

### Power-Up Sequence & Settling Delays

On power-on or soft reset, both BMI160 sensor cores boot in **Suspend Mode** (< 5 μA) and output stale/zero data until transitioned to Normal Mode. `begin()` handles this automatically:

1. `REG_CMD ← 0xB6` (`CMD_SOFT_RESET`) → wait **100 ms** (ASIC reloads OTP trim registers).
2. `REG_CMD ← 0x11` (`CMD_ACC_PM_NORMAL`) → wait **50 ms** (accelerometer analog front-end settles).
3. `REG_CMD ← 0x15` (`CMD_GYR_PM_NORMAL`) → wait **85 ms** (MEMS Coriolis drive loop locks).
4. Write default ranges (`±2g`, `±250 deg/s`) and ODR/DLPF (`100 Hz`, `OSR4`).

### Die Temperature Formula

```text
raw_temp = int16_t((TEMP_H << 8) | TEMP_L)
if raw_temp == -32768 (0x8000): reading is invalid (Error::TEMP_INVALID)
temp_C   = 23.0 + (raw_temp × 0.001953125)   // 1/512 °C per LSB
```

### Coordinate System & Conventions

- **Right-Handed Sensor Frame:**
  - `+X`: Forward
  - `+Y`: Left
  - `+Z`: Upward (`+1.0g` when lying flat on a horizontal table)
- **Euler Angles (Intrinsic Z-Y-X / Aerospace Yaw-Pitch-Roll):**
  - **Pitch:** Rotation about Y (`-90°` to `+90°`, nose up/down).
  - **Roll:** Rotation about X (`-180°` to `+180°`, bank left/right).
  - **Yaw:** Rotation about Z (`-180°` to `+180°`, heading; gyro-integrated since BMI160 is 6-DOF without a magnetometer).
- **Quaternion:** Hamilton unit quaternion `[qw, qx, qy, qz]` satisfying `qw² + qx² + qy² + qz² = 1.0`.

---

## 2. Library Architecture & Data Pipeline

`BMI160x` is structured into clean, single-responsibility C++ modules with **zero dynamic memory allocation** and **zero virtual dispatch**:

```text
+-------------------------------------------------------------------+
|                        BMI160x (Facade)                           |
|   readRaw()   |   readSensor()   |   readMotion()   |  temp/cfg   |
+---------------+------------------+------------------+-------------+
        |                  |                   |
        v                  v                   v
  [BMI160xBus]       [BMI160xDriver]     [BMI160xFusion]
  - I2C burst/reg    - Scale (LSB->unit) - Rollover-safe dt
  - 9-clock recovery - Gyro bias removal - ZUPT deadband
  - ESP32 mutex      - Axis remapping    - Dynamic accel gating
                                         - Complementary / Madgwick
                                         - Invert & Tare
```

### What Each Read Layer Runs

| Call | I2C Transaction | Scale + Bias + Remap | Orientation Fusion | Extra Temp I2C Read |
| :--- | :---: | :---: | :---: | :---: |
| `readRaw(raw)` | 12-byte burst (`0x0C–0x17`) | No | No | No |
| `readSensor(s)` | 12-byte burst (`0x0C–0x17`) | Yes | No | No |
| `readMotion(m)` | 12-byte burst (`0x0C–0x17`) | Yes | Yes | No |
| `readTemperature(t)` | 2-byte burst (`0x20–0x21`) | Temp formula | No | Yes (explicit) |

---

## 3. Data Structures & Enumerations

All types live in `namespace BMI160xTypes` ([`src/BMI160x_Types.h`](../src/BMI160x_Types.h)) and are re-exported directly under `BMI160x::` (e.g., `BMI160x::Motion`, `BMI160x::Axis::POS_X`).

### Structs

```cpp
struct RawData {
    int16_t ax, ay, az; // Raw accelerometer LSBs
    int16_t gx, gy, gz; // Raw gyroscope LSBs
};

struct SensorData {
    float ax, ay, az;      // Linear acceleration in g
    float gx, gy, gz;      // Angular velocity in deg/s (or rad/s)
    uint32_t timestamp_us; // micros() capture timestamp
};

struct Orientation {
    float pitch, roll, yaw; // Euler angles (deg or rad)
    float qw, qx, qy, qz;   // Hamilton unit quaternion
};

struct Motion {
    float ax, ay, az;       // Linear acceleration in g
    float gx, gy, gz;       // Angular velocity in deg/s (or rad/s)
    float pitch, roll, yaw; // Euler angles (deg or rad)
    float qw, qx, qy, qz;   // Hamilton unit quaternion
    uint32_t timestamp_us;  // micros() capture timestamp
};
```

### Enums

| Enum | Values |
| :--- | :--- |
| `AccelRange` | `G_2`, `G_4`, `G_8`, `G_16` |
| `GyroRange` | `DPS_125`, `DPS_250`, `DPS_500`, `DPS_1000`, `DPS_2000` |
| `OutputDataRate` | `HZ_25`, `HZ_50`, `HZ_100`, `HZ_200`, `HZ_400`, `HZ_800`, `HZ_1600` |
| `FilterBandwidth` | `OSR4` *(default)*, `OSR2`, `NORMAL` |
| `FusionMode` | `COMPLEMENTARY` *(default)*, `MADGWICK` |
| `AngleUnit` | `DEGREES` *(default)*, `RADIANS` |
| `Axis` | `POS_X`, `NEG_X`, `POS_Y`, `NEG_Y`, `POS_Z`, `NEG_Z` |
| `BusType` | `I2C` *(default)*, `SPI` |
| `Error` | `NONE`, `BUS_STUCK_OR_NO_PULLUP`, `CHIP_NOT_FOUND`, `I2C_WRITE_FAILED`, `I2C_READ_FAILED`, `INVALID_PARAMETER`, `MUTEX_TIMEOUT`, `TEMP_INVALID` |

---

## 4. Top-Level Facade API (`BMI160x`)

Include `#include <BMI160x.h>` and construct either:
- **I2C:** `BMI160x imu(Wire);` *(defaults to `Wire`)*
- **SPI:** `BMI160x imu(CS_PIN, SPI, 4000000);` *(or default `BMI160x imu;` + `imu.beginSPI(...)`)*

### Initialization

| Method | Description |
| :--- | :--- |
| `bool begin(uint8_t address = 0)` | **Universal (all MCUs, I2C or SPI).** Call `Wire.begin()` (for I2C) or `SPI.begin()` (for SPI) first. In SPI mode, issues the `0x7F` wake read before probing and again after soft reset. Sets defaults (`±2g`, `±250 deg/s`, `100 Hz`, `OSR4`) and aligns initial orientation to gravity. |
| `bool beginSPI(int cs_pin, SPIClass &spi = SPI, uint32_t spi_freq = 4000000)` | **4-Wire SPI initializer.** Configures the bus for SPI (`SPI_MODE0`, up to 10 MHz) and initializes the sensor. Call `SPI.begin()` first. |
| `bool begin(int sda, int scl, uint32_t frequency = 400000, uint8_t address = 0)` | **ESP32 / ESP8266 I2C convenience.** Runs 9-clock bus recovery, initializes `Wire.begin(sda, scl)` at 100 kHz for probing/reset, then raises I2C clock to `frequency`. |

### Layered Data Acquisition

| Method | Returns | Description |
| :--- | :---: | :--- |
| `bool readRaw(RawData &out)` | `bool` | Reads raw 16-bit signed LSBs (`0x0C`–`0x17`). Fastest possible read. |
| `bool readSensor(SensorData &out)` | `bool` | Reads calibrated `g` and `deg/s` (or `rad/s`) with bias removal and axis remapping. Updates `getLastSensor()`. Skips orientation fusion. |
| `bool readMotion(Motion &out)` | `bool` | Reads sensor data, advances active fusion filter using rollover-safe `dt`, and populates `out`. Updates both `getLastSensor()` and `getLastMotion()`. |
| `bool readTemperature(float &temp_c)` | `bool` | Reads silicon die temperature in °C. Returns `false` (`Error::TEMP_INVALID`) if register holds `0x8000`. |

### Cached Accessors

Return values from the most recent `readSensor()` or `readMotion()` call without triggering an I2C transaction:

- `const SensorData &getLastSensor() const`
- `const Motion &getLastMotion() const`
- `float getAccelX() const`, `getAccelY() const`, `getAccelZ() const`
- `float getGyroX() const`, `getGyroY() const`, `getGyroZ() const`
- `float getPitch() const`, `getRoll() const`, `getYaw() const`

### Sensor Configuration

| Method | Description |
| :--- | :--- |
| `bool setAccelRange(AccelRange range)` / `setAccelRange(uint8_t g)` | Sets `±2`, `±4`, `±8`, or `±16 g` and updates internal scaling factor. |
| `bool setGyroRange(GyroRange range)` / `setGyroRange(uint16_t dps)` | Sets `±125`, `±250`, `±500`, `±1000`, or `±2000 deg/s`. |
| `bool setDataRate(OutputDataRate odr)` / `setDataRate(uint16_t hz)` | Sets synchronized ODR (`25`–`1600 Hz`) for both accel and gyro cores while preserving DLPF mode. |
| `bool setDLPF(FilterBandwidth bw)` | Configures on-chip oversampling (`OSR4`, `OSR2`, `NORMAL`). |
| `void setAngleUnit(AngleUnit unit)` / `AngleUnit getAngleUnit() const` | Switches gyro and Euler outputs between `DEGREES` and `RADIANS`. |

### Orientation Filter Selection & Tuning

| Method | Default | Description |
| :--- | :---: | :--- |
| `void setFusionMode(FusionMode mode)` | `COMPLEMENTARY` | Switches between `COMPLEMENTARY` and `MADGWICK`, resetting and re-aligning orientation to gravity. |
| `FusionMode getFusionMode() const` | — | Returns the active fusion mode. |
| `void setComplementaryAlpha(float alpha)` | `0.98f` | Gyro trust factor in `[0.0, 1.0]` for the Complementary filter. Higher = smoother/more gyro trust, slower gravity correction. |
| `void setMadgwickBeta(float beta)` | `0.10f` | Gradient-descent convergence gain (rad/s) for Madgwick AHRS. |
| `void setDynamicAccelRejection(bool enable)` | `true` | Ignores accelerometer tilt correction when `\|a_norm - 1.0g\| > 0.25g` and linearly attenuates between `0.10g` and `0.25g`. |
| `void setZUPT(bool enable, float threshold_dps)` | `true, 0.35f` | Clamps gyro rates to `0.0` when `0.90g <= \|a\| <= 1.10g` and all gyro axes are below `threshold_dps`, eliminating static yaw drift. |
| `void resetOrientation()` | — | Resets angles/quaternion/timestamp and immediately re-aligns pitch & roll to the live gravity vector. |

### Mounting, Sign Inversion & Tare

| Method | Description |
| :--- | :--- |
| `void setAxisRemap(Axis x, Axis y, Axis z)` | Remaps sensor axes to your PCB/robot body frame using `POS_X/NEG_X/POS_Y/NEG_Y/POS_Z/NEG_Z`, then re-aligns attitude. |
| `void invertPitch/Roll/Yaw(bool invert = true)` | Flips sign of output Euler angle while keeping active tare consistent. |
| `bool isPitch/Roll/YawInverted() const` | Queries active sign inversion flags. |
| `void tare()` | Captures current orientation as `(0, 0, 0)` reference. |
| `void setTare(float p, float r, float y)` | Restores saved tare offsets (in active `AngleUnit`). |
| `void getTare(float &p, float &r, float &y) const` | Exports active tare offsets (in active `AngleUnit`). |
| `void getRawOrientation(float &p, float &r, float &y) const` | Reads un-inverted, un-tared internal attitude angles. |
| `void resetTare()` | Clears tare offsets back to `0`. |

### Stationary Gyro Calibration

| Method | Description |
| :--- | :--- |
| `bool calibrate(uint16_t samples = 200)` | Samples the stationary sensor paced to the active ODR (`1000 / ODR` ms per sample), averages gyro zero-rate bias offsets, and aligns initial attitude to the averaged gravity vector. |
| `void setGyroOffsets(float bx, float by, float bz)` | Manually loads sensor-frame gyro bias offsets in `deg/s` (e.g., from EEPROM or ESP32 NVS). |
| `void getGyroOffsets(float &bx, float &by, float &bz) const` | Exports current gyro bias offsets in `deg/s`. |

### Diagnostics & Low-Level Register Access

| Method | Description |
| :--- | :--- |
| `Error getLastError() const` | Returns the structured `Error` code from the last driver call. |
| `const char *getErrorString() const` | Returns a human-readable string describing the last error. |
| `bool isConnected()` | Probes `REG_CHIP_ID` (`0x00`) and verifies `0xD1`. |
| `bool softReset()` | Issues `CMD_SOFT_RESET` (`0xB6`), waits 100 ms, and re-wakes SPI mode automatically if using SPI. |
| `BusType getBusType() const` | Returns active transport (`BusType::I2C` or `BusType::SPI`). |
| `uint8_t getAddress() const` | Returns active 7-bit I2C address (`0x68` or `0x69`; `0` in SPI mode). |
| `int getCSPin() const` | Returns active SPI chip-select pin (`-1` in I2C mode). |
| `uint16_t getDataRate() const` | Returns active configured ODR in Hz. |
| `bool writeRegister(uint8_t reg, uint8_t value)` | Direct single-byte register write. |
| `bool readRegister(uint8_t reg, uint8_t &value)` | Direct single-byte register read. |
| `bool readBurst(uint8_t start_reg, uint8_t *buf, size_t len)` | Direct multi-byte burst read (1–255 bytes). |
| `BMI160xDriver &driver()` / `BMI160xFusion &fusion()` | Direct access to the underlying driver and fusion modules. |

---

## 5. Standalone Modular APIs

### `BMI160xDriver` (Hardware Only)

Header: `#include <BMI160x_Driver.h>`

Use `BMI160xDriver` directly when you only need `readRaw()`, `readSensor()`, `readTemperature()`, and `calibrateGyro()`—no fusion code or state is compiled into your firmware. See [`examples/07_ModularDriverOnly`](../examples/07_ModularDriverOnly/07_ModularDriverOnly.ino).

### `BMI160xFusion` (Pure Math Orientation Engine)

Header: `#include <BMI160x_Fusion.h>`

Zero Arduino/I2C dependencies; can run on any microcontroller or be unit-tested on a host PC:

```cpp
BMI160xFusion filter;
filter.setMode(BMI160xFusion::FusionMode::MADGWICK);
filter.alignToGravity(ax, ay, az);

// Deterministic dt update (in seconds):
BMI160xFusion::Orientation o = filter.update(ax, ay, az, gx_dps, gy_dps, gz_dps, 0.01f);

// Or rollover-safe 32-bit microsecond timestamp update:
o = filter.updateWithTimestamp(ax, ay, az, gx_dps, gy_dps, gz_dps, micros());
```

### `BMI160xBus` (I2C & SPI Transport + Bus Recovery)

Header: `#include <BMI160x_Bus.h>`

Provides dual-transport I2C (`TwoWire`) and 4-wire SPI (`SPIClass`, `SPI_MODE0`, up to 10 MHz) register I/O, `wakeSPI()` (dummy `0x7F` read), and `recoverBus(sda, scl)` (9 SCL pulses + manual STOP for stuck I2C buses), all protected by an RAII `BMI160xPlatform::ScopedLock` (FreeRTOS recursive mutex on ESP32, zero-cost no-op elsewhere).

---

## 6. Engineering Recipes & Best Practices

### Choosing Between Complementary and Madgwick

| Criterion | Complementary *(Default)* | Madgwick AHRS |
| :--- | :--- | :--- |
| **CPU / Flash Cost** | Very low (ideal for 8-bit Arduino Uno/Nano) | Moderate (best on 32-bit ESP32 / RP2040 / STM32) |
| **Near ±90° Pitch** | Subject to Euler gimbal lock near ±90° | Singularity-free quaternion integration |
| **Best For** | Balancing robots, tilt sensing, low-power MCUs | Drones, robotic arms, full 3D motion tracking |

### Polling Cadence

- Call `readMotion()` at a steady rate matching or slightly below your configured ODR (e.g., `100 Hz` ODR → poll every `10 ms` using non-blocking `millis()` or `micros()`).
- Avoid calling `delay()` for long periods between `readMotion()` calls; intervals larger than `200 ms` are clamped to `10 ms` internally to prevent integration blow-up.

### Persisting Calibration Across Reboots

Instead of requiring the device to remain motionless on every boot, calibrate once, read back offsets with `getGyroOffsets(bx, by, bz)` and `getTare(tp, tr, ty)`, store those 6 floats in **EEPROM** (Arduino AVR) or **Preferences / NVS** (ESP32), and restore them at startup with `setGyroOffsets()` and `setTare()`.

### Multi-Tasking Safety on ESP32

On ESP32, `BMI160xBus` automatically wraps every I2C transaction in a FreeRTOS recursive mutex (`BMI160x_Platform.h`). You can safely read `readMotion()` in a high-priority control task while polling `readTemperature()` from a lower-priority telemetry task—if the bus is contended longer than the lock timeout, the call fails cleanly with `Error::MUTEX_TIMEOUT` instead of corrupting the I2C bus.
