/**
 * @file 09_MultiIMU_SPI.ino
 * @brief Reading multiple BMI160 sensors on one shared SPI bus (separate CS pins).
 *
 * I2C only supports up to 2 BMI160 sensors per bus (0x68 and 0x69).
 * Using SPI, you can connect 3, 4, or more IMUs on the same MOSI/MISO/SCK lines
 * by giving each sensor its own Chip Select (CSB) GPIO pin.
 */

#include <Arduino.h>
#include <SPI.h>
#include <BMI160x.h>

#if defined(ESP32)
static constexpr int CS_SENSOR_A = 5;
static constexpr int CS_SENSOR_B = 17;
#else
static constexpr int CS_SENSOR_A = 10;
static constexpr int CS_SENSOR_B = 9;
#endif

BMI160x imuA;
BMI160x imuB;

void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }

    // IMPORTANT: Pull ALL chip-select pins HIGH before initializing any sensor on the shared bus
    pinMode(CS_SENSOR_A, OUTPUT);
    pinMode(CS_SENSOR_B, OUTPUT);
    digitalWrite(CS_SENSOR_A, HIGH);
    digitalWrite(CS_SENSOR_B, HIGH);

    SPI.begin();

    if (!imuA.beginSPI(CS_SENSOR_A, SPI, 4000000)) {
        Serial.print("IMU A init failed: ");
        Serial.println(imuA.getErrorString());
        while (true) { delay(500); }
    }

    if (!imuB.beginSPI(CS_SENSOR_B, SPI, 4000000)) {
        Serial.print("IMU B init failed: ");
        Serial.println(imuB.getErrorString());
        while (true) { delay(500); }
    }

    Serial.println("Calibrating both IMUs (keep still)...");
    imuA.calibrate(150);
    imuB.calibrate(150);
    imuA.tare();
    imuB.tare();
    Serial.println("Both IMUs online!");
}

void loop() {
    static uint32_t lastSampleMs = 0;
    static uint32_t lastPrintMs  = 0;
    const uint32_t now = millis();

    if (now - lastSampleMs >= 10) {
        lastSampleMs = now;
        BMI160x::Motion mA, mB;
        imuA.readMotion(mA);
        imuB.readMotion(mB);
    }

    if (now - lastPrintMs >= 50) {
        lastPrintMs = now;
        const BMI160x::Motion &a = imuA.getLastMotion();
        const BMI160x::Motion &b = imuB.getLastMotion();

        Serial.print("IMU_A (P/R): ");
        Serial.print(a.pitch, 1); Serial.print('/'); Serial.print(a.roll, 1);
        Serial.print("  ||  IMU_B (P/R): ");
        Serial.print(b.pitch, 1); Serial.print('/'); Serial.println(b.roll, 1);
    }
}
