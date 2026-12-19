/**
 * @file 07_ModularDriverOnly.ino
 * @brief Using BMI160xDriver directly with ZERO sensor-fusion RAM or Flash overhead.
 *
 * Ideal for memory-constrained 8-bit MCUs (Arduino Uno/Nano) or projects that supply
 * their own EKF / Kalman / ML pipeline and only need clean IMU acquisition.
 */

#include <Arduino.h>
#include <Wire.h>
#include <BMI160x_Driver.h>

BMI160xDriver imu;

void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }

    Wire.begin();
    if (!imu.begin()) {
        Serial.print("Driver init failed: ");
        Serial.println(imu.getErrorString());
        while (true) { delay(500); }
    }

    imu.setAccelRange(BMI160xDriver::AccelRange::G_2);
    imu.setGyroRange(BMI160xDriver::GyroRange::DPS_250);
    imu.calibrateGyro(200);
    Serial.println("ax,ay,az,gx,gy,gz");
}

void loop() {
    BMI160xDriver::SensorData s;
    if (imu.readSensor(s)) {
        Serial.print(s.ax, 3); Serial.print(',');
        Serial.print(s.ay, 3); Serial.print(',');
        Serial.print(s.az, 3); Serial.print(',');
        Serial.print(s.gx, 2); Serial.print(',');
        Serial.print(s.gy, 2); Serial.print(',');
        Serial.println(s.gz, 2);
    }
    delay(20); // ~50 Hz
}
