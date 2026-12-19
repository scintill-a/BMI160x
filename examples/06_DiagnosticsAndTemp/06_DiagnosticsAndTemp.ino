/**
 * @file 06_DiagnosticsAndTemp.ino
 * @brief Explicit die temperature reads, connection health checks, structured error messages,
 *        and ESP32 custom I2C pin + 9-clock bus recovery setup.
 */

#include <Arduino.h>
#include <Wire.h>
#include <BMI160x.h>

BMI160x imu;

void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }

#if defined(ESP32)
    // ESP32 overload: custom SDA/SCL pins, 400 kHz bus speed, and automatic 9-clock bus recovery
    bool ok = imu.begin(21, 22, 400000);
#else
    // Standard Arduino (Uno, Nano, Mega, RP2040, STM32, Teensy)
    Wire.begin();
    Wire.setClock(400000);
    bool ok = imu.begin();
#endif

    if (!ok) {
        Serial.print("Init error (code ");
        Serial.print(static_cast<uint8_t>(imu.getLastError()));
        Serial.print("): ");
        Serial.println(imu.getErrorString());
        while (true) { delay(500); }
    }

    Serial.print("BMI160 detected at I2C address 0x");
    Serial.println(imu.getAddress(), HEX);
}

void loop() {
    if (!imu.isConnected()) {
        Serial.println("Warning: BMI160 disconnected or bus error!");
        delay(500);
        return;
    }

    float tempC = 0.0f;
    if (imu.readTemperature(tempC)) {
        Serial.print("Die Temperature: ");
        Serial.print(tempC, 2);
        Serial.println(" C");
    } else {
        Serial.print("Temperature read failed: ");
        Serial.println(imu.getErrorString());
    }

    delay(500);
}
