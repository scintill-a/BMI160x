/**
 * @file 08_SPI_Basic.ino
 * @brief High-speed 4-wire SPI communication with the Bosch BMI160 (up to 10 MHz).
 *
 * Wiring (3.3V logic ONLY — use a level shifter on 5V Arduino Uno/Nano):
 *   Arduino Uno/Nano: MOSI=11 (SDA), MISO=12 (SA0/SDO), SCK=13 (SCL), CS=10 (CSB)
 *   ESP32 (VSPI):     MOSI=23 (SDA), MISO=19 (SA0/SDO), SCK=18 (SCL), CS=5  (CSB)
 */

#include <Arduino.h>
#include <SPI.h>
#include <BMI160x.h>

#if defined(ESP32)
static constexpr int BMI160_CS_PIN = 5;
static constexpr uint32_t SPI_CLOCK_HZ = 8000000; // 8 MHz on ESP32 (chip max: 10 MHz)
#else
static constexpr int BMI160_CS_PIN = 10;
static constexpr uint32_t SPI_CLOCK_HZ = 4000000; // 4 MHz on 16 MHz Arduino AVR
#endif

// Construct in SPI mode (or use default `BMI160x imu;` + `imu.beginSPI(...)` in setup)
BMI160x imu(BMI160_CS_PIN, SPI, SPI_CLOCK_HZ);

void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }

    SPI.begin();

    if (!imu.begin()) {
        Serial.print("BMI160x SPI init failed: ");
        Serial.println(imu.getErrorString());
        while (true) { delay(500); }
    }

    // SPI easily handles high Output Data Rates (e.g., 400-1600 Hz)
    imu.setAccelRange(BMI160x::AccelRange::G_4);
    imu.setGyroRange(BMI160x::GyroRange::DPS_500);
    imu.setDataRate(BMI160x::OutputDataRate::HZ_800);
    imu.setDLPF(BMI160x::FilterBandwidth::OSR2);

    Serial.println("Calibrating over SPI (keep sensor still)...");
    imu.calibrate(200);
    imu.tare();
    Serial.println("Ready!");
}

void loop() {
    static uint32_t lastSampleUs = 0;
    static uint32_t lastPrintMs  = 0;

    // 400 Hz attitude update loop (every 2,500 us)
    const uint32_t nowUs = micros();
    if (nowUs - lastSampleUs >= 2500) {
        lastSampleUs = nowUs;
        BMI160x::Motion m;
        imu.readMotion(m);
    }

    // 20 Hz serial telemetry
    const uint32_t nowMs = millis();
    if (nowMs - lastPrintMs >= 50) {
        lastPrintMs = nowMs;
        const BMI160x::Motion &m = imu.getLastMotion();

        Serial.print("SPI Pitch: "); Serial.print(m.pitch, 1);
        Serial.print(" | Roll: ");   Serial.print(m.roll, 1);
        Serial.print(" | Yaw: ");    Serial.println(m.yaw, 1);
    }
}
