#pragma once

#include <Wire.h>
#include <SPI.h>
#include "BMI160x_Platform.h"
#include "BMI160x_Registers.h"
#include "BMI160x_Types.h"

/**
 * @file BMI160x_Bus.h
 * @brief Thread-safe I2C and 4-wire SPI transport layer with I2C stuck-bus recovery.
 */

class BMI160xBus {
public:
    /**
     * @brief Constructs an I2C transport bound to the specified TwoWire peripheral.
     */
    explicit BMI160xBus(TwoWire &wire = Wire);

    /**
     * @brief Constructs a 4-wire SPI transport bound to the specified chip-select pin and SPIClass.
     * @param cs_pin Active-LOW chip select (CSB) GPIO pin.
     * @param spi Reference to SPIClass peripheral (defaults to SPI).
     * @param spi_freq SPI clock frequency in Hz (default 4 MHz; BMI160 supports up to 10 MHz).
     */
    BMI160xBus(int cs_pin, SPIClass &spi = SPI, uint32_t spi_freq = 4000000);

    void configureI2C(TwoWire &wire, uint8_t addr = BMI160xRegisters::I2C_ADDR_LOW);
    void configureSPI(int cs_pin, SPIClass &spi = SPI, uint32_t spi_freq = 4000000);

    BMI160xTypes::BusType getBusType() const { return _bus_type; }
    bool isSPI() const                       { return _bus_type == BMI160xTypes::BusType::SPI; }

    void setAddress(uint8_t addr) { _addr = addr; }
    uint8_t getAddress() const    { return _addr; }
    TwoWire *wire()               { return _wire; }

    int getCSPin() const             { return _cs_pin; }
    uint32_t getSPIFrequency() const { return _spi_freq; }
    SPIClass *spi()                  { return _spi; }

    BMI160xPlatform::RecursiveMutex &mutex() { return _mutex; }

    /**
     * @brief Switches the BMI160 serial interface into SPI mode via a CS rising edge / 0x7F dummy read.
     * @return true if SPI parameters are valid and wake sequence completed.
     */
    bool wakeSPI();

    /**
     * @brief Tests SDA/SCL pull-ups and issues a 9-clock recovery + STOP if SDA is held LOW (I2C only).
     */
    bool recoverBus(int sda, int scl);

    /**
     * @brief Writes a single byte to a BMI160 register over the active bus (I2C or SPI).
     */
    bool writeRegister(uint8_t reg, uint8_t value,
                       BMI160xTypes::Error *err = nullptr,
                       uint32_t timeout_ms = 50);

    /**
     * @brief Reads a single byte from a BMI160 register over the active bus (I2C or SPI).
     */
    bool readRegister(uint8_t reg, uint8_t &value,
                      BMI160xTypes::Error *err = nullptr,
                      uint32_t timeout_ms = 50);

    /**
     * @brief Reads consecutive bytes starting from start_reg in a single atomic transaction.
     */
    bool readBurst(uint8_t start_reg, uint8_t *buf, size_t length,
                   BMI160xTypes::Error *err = nullptr,
                   uint32_t timeout_ms = 20);

private:
    BMI160xTypes::BusType _bus_type = BMI160xTypes::BusType::I2C;

    // I2C state
    TwoWire *_wire = nullptr;
    uint8_t  _addr = BMI160xRegisters::I2C_ADDR_LOW;

    // SPI state
    SPIClass *_spi      = nullptr;
    int       _cs_pin   = -1;
    uint32_t  _spi_freq = 4000000;

    BMI160xPlatform::RecursiveMutex _mutex;
};
