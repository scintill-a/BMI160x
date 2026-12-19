#pragma once

#include <Wire.h>
#include <SPI.h>
#include "BMI160x_Driver.h"
#include "BMI160x_Fusion.h"
#include "BMI160x_Platform.h"
#include "BMI160x_Registers.h"
#include "BMI160x_Types.h"

/**
 * @file BMI160x.h
 * @brief Modern, cross-MCU Arduino & ESP32 library for the Bosch BMI160 6-axis IMU.
 *
 * Provides a clean 3-layer API:
 *   1. readRaw()         -> Unprocessed 16-bit signed register values
 *   2. readSensor()      -> Calibrated physical accel (g) & gyro (deg/s or rad/s), no fusion overhead
 *   3. readMotion()      -> Full sensor telemetry + orientation (Pitch, Roll, Yaw, Quaternions)
 *   4. readTemperature() -> Explicit silicon die temperature (°C)
 *
 * Defaults to the lightweight Complementary filter (cross-MCU friendly); switch to
 * Madgwick 6-DOF AHRS anytime via setFusionMode(BMI160x::FusionMode::MADGWICK).
 */

class BMI160x {
public:
    // Clean, collision-free scoped type aliases (BMI160x::Motion, BMI160x::RawData, ...)
    using RawData         = BMI160xTypes::RawData;
    using SensorData      = BMI160xTypes::SensorData;
    using Orientation     = BMI160xTypes::Orientation;
    using Motion          = BMI160xTypes::Motion;
    using AccelRange      = BMI160xTypes::AccelRange;
    using GyroRange       = BMI160xTypes::GyroRange;
    using OutputDataRate  = BMI160xTypes::OutputDataRate;
    using FilterBandwidth = BMI160xTypes::FilterBandwidth;
    using FusionMode      = BMI160xTypes::FusionMode;
    using AngleUnit       = BMI160xTypes::AngleUnit;
    using Axis            = BMI160xTypes::Axis;
    using BusType         = BMI160xTypes::BusType;
    using Error           = BMI160xTypes::Error;

    /// Constructs a BMI160x instance using I2C (default Wire).
    explicit BMI160x(TwoWire &wire = Wire);

    /// Constructs a BMI160x instance using 4-wire SPI.
    BMI160x(int cs_pin, SPIClass &spi = SPI, uint32_t spi_freq = 4000000);

    // Initialization
    bool begin(uint8_t address = 0);
    bool beginSPI(int cs_pin, SPIClass &spi = SPI, uint32_t spi_freq = 4000000);

#if defined(ESP32) || defined(ESP8266)
    bool begin(int sda, int scl, uint32_t frequency = 400000, uint8_t address = 0);
#endif

    // Layered Telemetry Reads (explicit error returns, zero silent failures)
    bool readRaw(RawData &out);
    bool readSensor(SensorData &out);
    bool readMotion(Motion &out);
    bool readTemperature(float &temp_c);

    // Cached Accessors (reflect the latest readSensor() / readMotion() call)
    const SensorData &getLastSensor() const { return _last_sensor; }
    const Motion     &getLastMotion() const { return _last_motion; }

    float getAccelX() const { return _last_sensor.ax; }
    float getAccelY() const { return _last_sensor.ay; }
    float getAccelZ() const { return _last_sensor.az; }
    float getGyroX()  const { return _last_sensor.gx; }
    float getGyroY()  const { return _last_sensor.gy; }
    float getGyroZ()  const { return _last_sensor.gz; }
    float getPitch()  const { return _last_motion.pitch; }
    float getRoll()   const { return _last_motion.roll; }
    float getYaw()    const { return _last_motion.yaw; }

    // Hardware Configuration
    bool setAccelRange(AccelRange range)       { return _driver.setAccelRange(range); }
    bool setAccelRange(uint8_t g)              { return _driver.setAccelRange(g); }
    bool setGyroRange(GyroRange range)         { return _driver.setGyroRange(range); }
    bool setGyroRange(uint16_t dps)            { return _driver.setGyroRange(dps); }
    bool setDataRate(OutputDataRate odr)       { return _driver.setDataRate(odr); }
    bool setDataRate(uint16_t hz)              { return _driver.setDataRate(hz); }
    bool setDLPF(FilterBandwidth bw)           { return _driver.setDLPF(bw); }
    void setAngleUnit(AngleUnit unit);
    AngleUnit getAngleUnit() const             { return _driver.getAngleUnit(); }

    // Orientation Filter Selection & Tuning
    void setFusionMode(FusionMode mode);
    FusionMode getFusionMode() const               { return _fusion.getMode(); }
    void setComplementaryAlpha(float alpha = 0.98f) { _fusion.setComplementaryAlpha(alpha); }
    void setMadgwickBeta(float beta = 0.10f)        { _fusion.setMadgwickBeta(beta); }
    void setDynamicAccelRejection(bool enable)      { _fusion.setDynamicAccelRejection(enable); }
    void setZUPT(bool enable, float threshold_dps = 0.35f) { _fusion.setZUPT(enable, threshold_dps); }
    void resetOrientation();

    // Mounting Orientation, Inversion & Tare
    void setAxisRemap(Axis x_axis, Axis y_axis, Axis z_axis);
    void invertPitch(bool invert = true);
    void invertRoll(bool invert = true);
    void invertYaw(bool invert = true);
    bool isPitchInverted() const { return _fusion.isPitchInverted(); }
    bool isRollInverted()  const { return _fusion.isRollInverted(); }
    bool isYawInverted()   const { return _fusion.isYawInverted(); }

    void tare();
    void setTare(float pitch_offset, float roll_offset, float yaw_offset);
    void getTare(float &pitch_offset, float &roll_offset, float &yaw_offset) const;
    void getRawOrientation(float &raw_pitch, float &raw_roll, float &raw_yaw) const;
    void resetTare();

    // Stationary Gyro Bias Calibration
    bool calibrate(uint16_t samples = 200);
    void setGyroOffsets(float bx_dps, float by_dps, float bz_dps) { _driver.setGyroOffsets(bx_dps, by_dps, bz_dps); }
    void getGyroOffsets(float &bx_dps, float &by_dps, float &bz_dps) const { _driver.getGyroOffsets(bx_dps, by_dps, bz_dps); }

    // Diagnostics & Low-Level Access
    Error getLastError() const          { return _driver.getLastError(); }
    const char *getErrorString() const  { return _driver.getErrorString(); }
    bool isConnected()                  { return _driver.isConnected(); }
    bool softReset()                    { return _driver.softReset(); }
    BusType getBusType() const          { return _driver.getBusType(); }
    uint8_t getAddress() const          { return _driver.getAddress(); }
    int getCSPin() const                { return _driver.getCSPin(); }
    uint16_t getDataRate() const        { return _driver.getDataRate(); }

    bool writeRegister(uint8_t reg, uint8_t value) { return _driver.writeRegister(reg, value); }
    bool readRegister(uint8_t reg, uint8_t &value) { return _driver.readRegister(reg, value); }
    bool readBurst(uint8_t start_reg, uint8_t *buf, size_t length) { return _driver.readBurst(start_reg, buf, length); }

    // Escape Hatches to Underlying Modules
    BMI160xDriver       &driver()       { return _driver; }
    const BMI160xDriver &driver() const { return _driver; }
    BMI160xFusion       &fusion()       { return _fusion; }
    const BMI160xFusion &fusion() const { return _fusion; }

private:
    BMI160xDriver _driver;
    BMI160xFusion _fusion;

    SensorData _last_sensor;
    Motion     _last_motion;

    void _syncCachedOrientation();
};
