# BMI160_ESPx

An ESP32 Arduino/PlatformIO library for the Bosch BMI160 6-axis accelerometer and gyroscope.

It handles I2C communication, sensor configuration, basic bus recovery, stationary calibration, and orientation estimation (Complementary filter or Madgwick AHRS).

---

## What It Includes

- **6-Axis Motion & Temp:** 3-axis acceleration (`ax, ay, az`), 3-axis angular velocity (`gx, gy, gz`), and die temperature.
- **Orientation Estimation:** Pitch, roll, yaw, and quaternions using a lightweight Complementary filter by default (with Madgwick AHRS available).
- **Drift & Motion Rejection:** Stationary deadband (ZUPT) to prevent yaw drift when still, plus dynamic acceleration rejection during shock.
- **Bus Recovery & Discovery:** Auto-detects `0x68` and `0x69`, with 9-clock recovery if the I2C bus hangs.
- **Coordinate Transformations:** Axis remapping (`setAxisRemap`), sign inversion (`invertPitch/Roll/Yaw`), and 1-call zero reference (`tare()`).
- **Thread Safety:** FreeRTOS recursive mutex protecting concurrent I2C transactions.

---

## Installation

### PlatformIO

Add the repository URL to `lib_deps` in `platformio.ini`:

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
lib_deps =
    https://github.com/scintill-a/BMI160_ESPx.git
```

### Arduino IDE

1. Download this repository as a `.zip` file:
   - Click the green **Code** button at the top of the repository on GitHub and select **Download ZIP** (or [download directly](https://github.com/scintill-a/BMI160_ESPx/archive/refs/heads/main.zip)).
2. In the Arduino IDE, navigate to **Sketch** &rarr; **Include Library** &rarr; **Add .ZIP Library...**.
3. Select the downloaded `.zip` file.
4. Open an example from **File** &rarr; **Examples** &rarr; **BMI160_ESPx** &rarr; **01_BasicMotion**.

> [!TIP]
> If extracting manually, ensure the folder inside `Arduino/libraries/` is named `BMI160_ESPx` (remove any `-main` suffix added by GitHub) and restart the Arduino IDE.

---

## Wiring

| BMI160 Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **VCC** | **3.3V** | Connect to 3.3V power (not 5V). |
| **GND** | **GND** | Ground. |
| **SDA** | **GPIO 21** | Default ESP32 I2C data pin. |
| **SCL** | **GPIO 22** | Default ESP32 I2C clock pin. |
| **SA0 / SDO** | *(Leave floating)* | Optional. Pulled to GND (`0x68`) by default. Connect to 3.3V for `0x69`. |

---

## Quick Start

```cpp
#include <Arduino.h>
#include <BMI160_ESPx.h>

BMI160_ESPx imu;

void setup() {
    Serial.begin(115200);

    // Initialize with SDA=21, SCL=22
    if (!imu.begin(21, 22)) {
        Serial.println("BMI160 not detected. Check wiring.");
        while (1) delay(100);
    }

    // Set full-scale ranges and rate:
    imu.setAccelRange(2);   // ±2g
    imu.setGyroRange(250);  // ±250 °/s
    imu.setDataRate(100);   // 100 Hz

    // Keep the sensor still while calibrating gyro bias
    imu.calibrate(200);
}

void loop() {
    Motion m = imu.read();
    Serial.printf("Pitch: %6.1f° | Roll: %6.1f° | Yaw: %6.1f°\n", m.pitch, m.roll, m.yaw);
    delay(20);
}
```

---

## Orientation Filters

### 1. Complementary Filter (Default)
A lightweight filter combining integrated gyro rates with gravity tilt (ideal for low-overhead orientation estimation):
```cpp
imu.setFusionAlgorithm(FusionMode::COMPLEMENTARY); // Default
imu.setFilterWeight(0.98f);                        // Alpha weight in [0.0, 1.0] (default: 0.98f)
```
Outputs pitch, roll, yaw, and computed quaternions (`m.qw, m.qx, m.qy, m.qz`).

### 2. Madgwick AHRS
Combines accelerometer and gyroscope data using gradient descent orientation estimation:
```cpp
imu.setFusionAlgorithm(FusionMode::MADGWICK);
imu.setMadgwickBeta(0.1f);                    // Filter gain (default: 0.1f)
```

---

## Common Methods

### Setup & Calibration
```cpp
bool begin(int sda = 21, int scl = 22, uint32_t frequency = 400000, uint8_t address = 0);
void calibrate(uint16_t samples = 200);
uint8_t getAddress(); // Returns detected I2C address (0x68 or 0x69)
```

### Reading Telemetry
```cpp
Motion read();                 // Returns populated Motion struct
bool read(Motion &m);          // Pass-by-reference read, returns true on success
const Motion& getLastMotion(); // Reference to the last read sample
float getPitch();              // Current pitch angle
float getRoll();               // Current roll angle
float getYaw();                // Current yaw angle
float getTemperature();        // Die temperature in °C
```

### Configuration
```cpp
imu.setAccelRange(2);               // 2, 4, 8, 16 (in g)
imu.setGyroRange(250);              // 125, 250, 500, 1000, 2000 (in °/s)
imu.setDataRate(100);               // 25, 50, 100, 200, 400, 800, 1600 (in Hz)
imu.setDLPF(FilterBandwidth::OSR4); // OSR4, OSR2, NORMAL
imu.setDegrees(true);               // true for degrees (°), false for radians
```

### Offsets & Coordinate Remapping
```cpp
imu.setAxisRemap(1, 2, 3); // Map sensor axes (+/-1, +/-2, +/-3) to board orientation
imu.invertPitch(true);     // Invert pitch direction
imu.tare();                // Set current orientation as zero reference
imu.resetTare();           // Clear tare offsets back to zero
```

---

## Examples

Example sketches are in the [examples/](examples/) folder:
- **[01_BasicMotion](examples/01_BasicMotion/01_BasicMotion.ino)**: Initializing the sensor and reading orientation.
- **[02_SensorFusion](examples/02_SensorFusion/02_SensorFusion.ino)**: Tuning Madgwick and Complementary filters.

---

## License

MIT License. See [LICENSE](LICENSE) for details.
