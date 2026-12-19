/**
 * @file 05_CalibrationAndMount.ino
 * @brief Axis remapping, angle sign inversion, persisting gyro offsets, and tare zeroing.
 *
 * Useful when the BMI160 is mounted sideways, upside-down, or rotated inside an enclosure.
 */

#include <Arduino.h>
#include <Wire.h>
#include <BMI160x.h>

BMI160x imu;

void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }

    Wire.begin();
    if (!imu.begin()) {
        Serial.print("BMI160x init failed: ");
        Serial.println(imu.getErrorString());
        while (true) { delay(500); }
    }

    // Example: sensor mounted rotated 90 degrees around the Z-axis
    imu.setAxisRemap(BMI160x::Axis::POS_Y,
                     BMI160x::Axis::NEG_X,
                     BMI160x::Axis::POS_Z);

    // Optional: flip pitch sign convention
    imu.invertPitch(true);

    // Calibrate once and print the offsets so you can save them to EEPROM / NVS
    Serial.println("Calibrating (keep sensor still)...");
    imu.calibrate(200);

    float bx = 0.0f, by = 0.0f, bz = 0.0f;
    imu.getGyroOffsets(bx, by, bz);
    Serial.print("Gyro offsets (dps): ");
    Serial.print(bx, 4); Serial.print(", ");
    Serial.print(by, 4); Serial.print(", ");
    Serial.println(bz, 4);

    // On future boots, skip calibrate() and restore saved offsets directly:
    // imu.setGyroOffsets(bx, by, bz);

    // Zero current mounting tilt as (0, 0, 0)
    imu.tare();
}

void loop() {
    BMI160x::Motion m;
    if (imu.readMotion(m)) {
        Serial.print("Tared Pitch: "); Serial.print(m.pitch, 1);
        Serial.print(" | Roll: ");     Serial.print(m.roll, 1);
        Serial.print(" | Yaw: ");      Serial.println(m.yaw, 1);
    }
    delay(50);
}
