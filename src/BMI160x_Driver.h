#pragma once

#include <Wire.h>
#include <SPI.h>
#include "BMI160x_Bus.h"
#include "BMI160x_Platform.h"
#include "BMI160x_Registers.h"
#include "BMI160x_Types.h"

/**
 * @file BMI160x_Driver.h
 * @brief Pure, cross-MCU hardware driver for the Bosch BMI160 6-axis IMU (I2C & 4-wire SPI).
 *
 * Handles bus initialization, configuration, raw/scaled sensor reads, die
 * temperature, stationary gyro bias calibration, and body-frame axis remapping
 * with zero sensor-fusion overhead.
 */

class BMI160xDriver {
public:
    using RawData         = BMI160xTypes::RawData;
    using SensorData      = BMI160xTypes::SensorData;
    using AccelRange      = BMI160xTypes::AccelRange;
    using GyroRange       = BMI160xTypes::GyroRange;
    using OutputDataRate  = BMI160xTypes::OutputDataRate;
    using FilterBandwidth = BMI160xTypes::FilterBandwidth;
    using AngleUnit       = BMI160xTypes::AngleUnit;
    using Axis            = BMI160xTypes::Axis;
    using BusType         = BMI160xTypes::BusType;
    using Error           = BMI160xTypes::Error;

    /// Constructs a driver configured for I2C (default Wire).
    explicit BMI160xDriver(TwoWire &wire = Wire);

    /// Constructs a driver configured for 4-wire SPI.
    BMI160xDriver(int cs_pin, SPIClass &spi = SPI, uint32_t spi_freq = 4000000);

    /**
     * @brief Initializes the BMI160 on the configured bus (call Wire.begin() or SPI.begin() first).
     * @param address 7-bit I2C address (0x68 or 0x69; 0 to auto-probe). Ignored in SPI mode.
     * @return true on success; inspect getLastError() / getErrorString() on failure.
     */
    bool begin(uint8_t address = 0);

    /**
     * @brief Configures 4-wire SPI and initializes the BMI160 (call SPI.begin() first).
     * @param cs_pin Active-LOW chip select (CSB) GPIO pin.
     * @param spi Reference to SPIClass peripheral (default SPI).
     * @param spi_freq SPI clock speed in Hz (default 4 MHz; max 10 MHz).
     */
    bool beginSPI(int cs_pin, SPIClass &spi = SPI, uint32_t spi_freq = 4000000);

#if defined(ESP32) || defined(ESP8266)
    /**
     * @brief Convenience I2C initializer for ESP32/ESP8266 with custom SDA/SCL pins, bus recovery, and clock speed.
     */
    bool begin(int sda, int scl, uint32_t frequency = 400000, uint8_t address = 0);
#endif

    // Data Acquisition
    bool readRaw(RawData &out);
    bool readSensor(SensorData &out);
    bool readSensorDeg(SensorData &out);
    bool readTemperature(float &temp_c);

    // Hardware Configuration
    bool setAccelRange(AccelRange range);
    bool setAccelRange(uint8_t g);
    bool setGyroRange(GyroRange range);
    bool setGyroRange(uint16_t dps);
    bool setDataRate(OutputDataRate odr);
    bool setDataRate(uint16_t hz);
    bool setDLPF(FilterBandwidth bw);

    void setAngleUnit(AngleUnit unit) { _angle_unit = unit; }
    AngleUnit getAngleUnit() const    { return _angle_unit; }

    // Coordinate Frame & Gyro Calibration
    void setAxisRemap(Axis x_axis, Axis y_axis, Axis z_axis);

    /**
     * @brief Averages stationary gyroscope zero-rate bias offsets (sensor must be kept still).
     *        Sample spacing automatically adapts to the configured Output Data Rate (ODR).
     */
    bool calibrateGyro(uint16_t samples = 200,
                       float *mean_ax = nullptr,
                       float *mean_ay = nullptr,
                       float *mean_az = nullptr);

    void setGyroOffsets(float bx_dps, float by_dps, float bz_dps);
    void getGyroOffsets(float &bx_dps, float &by_dps, float &bz_dps) const;

    // Diagnostics & Low-Level Access
    bool isConnected();
    bool softReset();
    BusType getBusType() const   { return _bus.getBusType(); }
    uint8_t getAddress() const   { return _bus.getAddress(); }
    int getCSPin() const         { return _bus.getCSPin(); }
    uint16_t getDataRate() const { return _active_odr_hz; }

    Error getLastError() const         { return _last_error; }
    const char *getErrorString() const { return BMI160xTypes::errorToString(_last_error); }

    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegister(uint8_t reg, uint8_t &value);
    bool readBurst(uint8_t start_reg, uint8_t *buf, size_t length);

    BMI160xBus &bus() { return _bus; }

private:
    BMI160xBus _bus;
    Error _last_error = Error::NONE;

    AngleUnit       _angle_unit    = AngleUnit::DEGREES;
    FilterBandwidth _active_bw     = FilterBandwidth::OSR4;
    uint16_t        _active_odr_hz = 100;

    float _accel_scale = 16384.0f; // ±2g
    float _gyro_scale  = 131.2f;   // ±250 deg/s

    float _bias_gx = 0.0f;
    float _bias_gy = 0.0f;
    float _bias_gz = 0.0f;

    Axis _remap_x = Axis::POS_X;
    Axis _remap_y = Axis::POS_Y;
    Axis _remap_z = Axis::POS_Z;

    bool _probeChipId(uint8_t address);
};
