/**
 * @file 03_Orientation.ino
 * @brief Plug-and-play Pitch, Roll, Yaw, and Quaternions using the default Complementary filter.
 *
 * Demonstrates non-blocking 100 Hz sensor fusion paired with 20 Hz serial telemetry.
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

    // Default orientation filter is Complementary (lightweight on all MCUs)
    imu.setDataRate(BMI160x::OutputDataRate::HZ_100);

    Serial.println("Calibrating (keep sensor still)...");
    imu.calibrate(200);
    imu.tare(); // Zero Pitch, Roll, and Yaw to the current physical pose
    Serial.println("Ready!");
}

void loop() {
    static uint32_t lastSampleMs = 0;
    static uint32_t lastPrintMs  = 0;
    const uint32_t now = millis();

    // Update orientation at 100 Hz (every 10 ms)
    if (now - lastSampleMs >= 10) {
        lastSampleMs = now;
        BMI160x::Motion m;
        imu.readMotion(m);
    }

    // Print telemetry at 20 Hz (every 50 ms) using cached last motion
    if (now - lastPrintMs >= 50) {
        lastPrintMs = now;
        const BMI160x::Motion &m = imu.getLastMotion();

        Serial.print("Pitch: "); Serial.print(m.pitch, 1);
        Serial.print(" | Roll: "); Serial.print(m.roll, 1);
        Serial.print(" | Yaw: ");  Serial.println(m.yaw, 1);
    }
}
