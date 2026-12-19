/**
 * @file 02_AccelGyro.ino
 * @brief Read calibrated physical accelerometer (g) and gyroscope (deg/s) values.
 *
 * Uses readSensor() which applies scaling, gyro bias subtraction, and axis
 * remapping WITHOUT running any orientation fusion filter. Ideal for data
 * logging, machine learning pipelines, or custom control filters.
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

    // Configure measurement ranges, sample rate, and hardware anti-aliasing filter
    imu.setAccelRange(BMI160x::AccelRange::G_4);     // +/- 4g
    imu.setGyroRange(BMI160x::GyroRange::DPS_500);   // +/- 500 deg/s
    imu.setDataRate(BMI160x::OutputDataRate::HZ_100);
    imu.setDLPF(BMI160x::FilterBandwidth::OSR4);     // 4x oversampling

    Serial.println("Calibrating gyro bias (keep sensor still)...");
    if (!imu.calibrate(200)) {
        Serial.print("Calibration warning: ");
        Serial.println(imu.getErrorString());
    }
    Serial.println("Ready!");
}

void loop() {
    BMI160x::SensorData s;
    if (imu.readSensor(s)) {
        Serial.print("ACC (g): ");
        Serial.print(s.ax, 2); Serial.print(", ");
        Serial.print(s.ay, 2); Serial.print(", ");
        Serial.print(s.az, 2);
        Serial.print(" | GYR (dps): ");
        Serial.print(s.gx, 1); Serial.print(", ");
        Serial.print(s.gy, 1); Serial.print(", ");
        Serial.println(s.gz, 1);
    }
    delay(50); // 20 Hz
}
