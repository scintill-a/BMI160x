/**
 * @file 01_RawReadings.ino
 * @brief Read unprocessed signed 16-bit register integers directly from the BMI160.
 *
 * Output format is CSV (compatible with Arduino Serial Monitor & Serial Plotter):
 *   ax,ay,az,gx,gy,gz
 *
 * Works on Arduino Uno/Nano/Mega, ESP32, RP2040, STM32, Teensy, etc.
 * WARNING: BMI160 is a 3.3V sensor. Use 3.3V power and logic level shifting on 5V boards.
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

    Serial.println("ax,ay,az,gx,gy,gz");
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
    delay(20); // ~50 Hz
}
