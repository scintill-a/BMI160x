/**
 * @file 04_MadgwickAHRS.ino
 * @brief Switching orientation filters (Complementary vs. Madgwick 6-DOF AHRS) and tuning drift rejection.
 *
 * Shows how to select Madgwick quaternion fusion, tune convergence gain (beta),
 * and configure ZUPT + dynamic acceleration rejection.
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

    imu.setDataRate(BMI160x::OutputDataRate::HZ_100);

    // --- Orientation Filter Selection ---
    // Option 1: Madgwick 6-DOF Quaternion AHRS (gimbal-lock free 3D orientation)
    imu.setFusionMode(BMI160x::FusionMode::MADGWICK);
    imu.setMadgwickBeta(0.10f);

    // Option 2: Complementary Filter (default — lighter for 8-bit Arduino Uno)
    // imu.setFusionMode(BMI160x::FusionMode::COMPLEMENTARY);
    // imu.setComplementaryAlpha(0.98f);

    // Shock & stationary drift protection (supported by both filters)
    imu.setDynamicAccelRejection(true);
    imu.setZUPT(true, 0.35f);

    Serial.println("Calibrating (keep sensor still)...");
    imu.calibrate(200);
    Serial.println("Ready!");
}

void loop() {
    static uint32_t lastSampleMs = 0;
    static uint32_t lastPrintMs  = 0;
    const uint32_t now = millis();

    if (now - lastSampleMs >= 10) {
        lastSampleMs = now;
        BMI160x::Motion m;
        imu.readMotion(m);
    }

    if (now - lastPrintMs >= 50) {
        lastPrintMs = now;
        const BMI160x::Motion &m = imu.getLastMotion();

        Serial.print("Pitch:"); Serial.print(m.pitch, 1);
        Serial.print(" Roll:"); Serial.print(m.roll, 1);
        Serial.print(" Yaw:");  Serial.print(m.yaw, 1);
        Serial.print(" Quat:[");
        Serial.print(m.qw, 3); Serial.print(',');
        Serial.print(m.qx, 3); Serial.print(',');
        Serial.print(m.qy, 3); Serial.print(',');
        Serial.print(m.qz, 3); Serial.println(']');
    }
}
