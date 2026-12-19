#include "BMI160x_Bus.h"

using namespace BMI160xRegisters;
using BMI160xTypes::BusType;
using BMI160xTypes::Error;

BMI160xBus::BMI160xBus(TwoWire &wire)
    : _bus_type(BusType::I2C), _wire(&wire), _addr(I2C_ADDR_LOW),
      _spi(nullptr), _cs_pin(-1), _spi_freq(4000000) {}

BMI160xBus::BMI160xBus(int cs_pin, SPIClass &spi, uint32_t spi_freq)
    : _bus_type(BusType::SPI), _wire(nullptr), _addr(0),
      _spi(&spi), _cs_pin(cs_pin), _spi_freq(spi_freq > 0 ? spi_freq : 4000000) {}

void BMI160xBus::configureI2C(TwoWire &wire, uint8_t addr) {
    _bus_type = BusType::I2C;
    _wire     = &wire;
    _addr     = addr;
}

void BMI160xBus::configureSPI(int cs_pin, SPIClass &spi, uint32_t spi_freq) {
    _bus_type = BusType::SPI;
    _spi      = &spi;
    _cs_pin   = cs_pin;
    _spi_freq = (spi_freq > 0) ? spi_freq : 4000000;
    _addr     = 0;
}

bool BMI160xBus::wakeSPI() {
    if (!isSPI() || _spi == nullptr || _cs_pin < 0) {
        return false;
    }

    pinMode(_cs_pin, OUTPUT);
    digitalWrite(_cs_pin, HIGH);
    BMI160xPlatform::delayMs(1);

    // Bosch BMI160 datasheet §3.2.1: single dummy read of 0x7F switches the chip into SPI mode
    uint8_t dummy = 0;
    const bool ok = readRegister(REG_SPI_WAKE_DUMMY, dummy, nullptr, 50);
    BMI160xPlatform::delayMs(1);
    return ok;
}

bool BMI160xBus::recoverBus(int sda, int scl) {
    if (sda < 0 || scl < 0) {
        return true;
    }

    pinMode(sda, INPUT_PULLUP);
    pinMode(scl, INPUT_PULLUP);
    BMI160xPlatform::delayMs(10);

    if (digitalRead(sda) == LOW || digitalRead(scl) == LOW) {
        // If a slave holds SDA LOW mid-transaction, clock SCL 9 times to release it
        if (digitalRead(sda) == LOW) {
            pinMode(scl, OUTPUT);
            for (uint8_t i = 0; i < 9; ++i) {
                digitalWrite(scl, LOW);
                BMI160xPlatform::delayUs(5);
                digitalWrite(scl, HIGH);
                BMI160xPlatform::delayUs(5);
            }

            // Generate manual STOP condition (SDA LOW -> SCL HIGH -> SDA HIGH)
            pinMode(sda, OUTPUT);
            digitalWrite(sda, LOW);
            BMI160xPlatform::delayUs(5);
            digitalWrite(scl, HIGH);
            BMI160xPlatform::delayUs(5);
            digitalWrite(sda, HIGH);
            BMI160xPlatform::delayUs(5);

            pinMode(sda, INPUT_PULLUP);
            pinMode(scl, INPUT_PULLUP);
            BMI160xPlatform::delayMs(10);
        }

        if (digitalRead(sda) == LOW || digitalRead(scl) == LOW) {
            return false;
        }
    }
    return true;
}

bool BMI160xBus::writeRegister(uint8_t reg, uint8_t value, Error *err, uint32_t timeout_ms) {
    BMI160xPlatform::ScopedLock guard(_mutex, timeout_ms);
    if (!guard.acquired()) {
        if (err != nullptr) *err = Error::MUTEX_TIMEOUT;
        return false;
    }

    if (isSPI()) {
        if (_spi == nullptr || _cs_pin < 0) {
            if (err != nullptr) *err = Error::INVALID_PARAMETER;
            return false;
        }

        _spi->beginTransaction(SPISettings(_spi_freq, MSBFIRST, SPI_MODE0));
        digitalWrite(_cs_pin, LOW);
        _spi->transfer(static_cast<uint8_t>(reg & SPI_WRITE_MASK));
        _spi->transfer(value);
        digitalWrite(_cs_pin, HIGH);
        _spi->endTransaction();
        BMI160xPlatform::delayUs(2); // Minimum inter-write idle time in Normal mode

        if (err != nullptr) *err = Error::NONE;
        return true;
    }

    if (_wire == nullptr) {
        if (err != nullptr) *err = Error::INVALID_PARAMETER;
        return false;
    }

    _wire->beginTransmission(_addr);
    _wire->write(reg);
    _wire->write(value);
    if (_wire->endTransmission(true) != 0) {
        if (err != nullptr) *err = Error::I2C_WRITE_FAILED;
        return false;
    }

    if (err != nullptr) *err = Error::NONE;
    return true;
}

bool BMI160xBus::readRegister(uint8_t reg, uint8_t &value, Error *err, uint32_t timeout_ms) {
    return readBurst(reg, &value, 1, err, timeout_ms);
}

bool BMI160xBus::readBurst(uint8_t start_reg, uint8_t *buf, size_t length, Error *err, uint32_t timeout_ms) {
    if (buf == nullptr || length == 0 || length > 255) {
        if (err != nullptr) *err = Error::INVALID_PARAMETER;
        return false;
    }

    BMI160xPlatform::ScopedLock guard(_mutex, timeout_ms);
    if (!guard.acquired()) {
        if (err != nullptr) *err = Error::MUTEX_TIMEOUT;
        return false;
    }

    if (isSPI()) {
        if (_spi == nullptr || _cs_pin < 0) {
            if (err != nullptr) *err = Error::INVALID_PARAMETER;
            return false;
        }

        _spi->beginTransaction(SPISettings(_spi_freq, MSBFIRST, SPI_MODE0));
        digitalWrite(_cs_pin, LOW);
        _spi->transfer(static_cast<uint8_t>(start_reg | SPI_READ_BIT));
        for (size_t i = 0; i < length; ++i) {
            buf[i] = _spi->transfer(0x00);
        }
        digitalWrite(_cs_pin, HIGH);
        _spi->endTransaction();

        if (err != nullptr) *err = Error::NONE;
        return true;
    }

    if (_wire == nullptr) {
        if (err != nullptr) *err = Error::INVALID_PARAMETER;
        return false;
    }

    _wire->beginTransmission(_addr);
    _wire->write(start_reg);
    if (_wire->endTransmission(false) != 0) {
        if (err != nullptr) *err = Error::I2C_READ_FAILED;
        return false;
    }

    const uint8_t req_len = static_cast<uint8_t>(length);
    const size_t got = _wire->requestFrom(static_cast<uint8_t>(_addr), req_len);
    if (got != length) {
        if (err != nullptr) *err = Error::I2C_READ_FAILED;
        return false;
    }

    for (size_t i = 0; i < length; ++i) {
        buf[i] = static_cast<uint8_t>(_wire->read());
    }

    if (err != nullptr) *err = Error::NONE;
    return true;
}
