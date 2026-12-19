#include "BMI160x_Driver.h"

using namespace BMI160xRegisters;
using BMI160xTypes::unpackInt16LE;
using BMI160xTypes::remapAxisValue;

BMI160xDriver::BMI160xDriver(TwoWire &wire) : _bus(wire) {}

BMI160xDriver::BMI160xDriver(int cs_pin, SPIClass &spi, uint32_t spi_freq)
    : _bus(cs_pin, spi, spi_freq) {}

bool BMI160xDriver::_probeChipId(uint8_t address) {
    uint8_t chip_id = 0;

    if (_bus.isSPI()) {
        if (!_bus.wakeSPI()) {
            _last_error = Error::INVALID_PARAMETER;
            return false;
        }
        if (_bus.readRegister(REG_CHIP_ID, chip_id, &_last_error) && chip_id == CHIP_ID_EXPECTED) {
            return true;
        }
        _last_error = Error::CHIP_NOT_FOUND;
        return false;
    }

    if (address != 0) {
        _bus.setAddress(address);
        if (_bus.readRegister(REG_CHIP_ID, chip_id, &_last_error) && chip_id == CHIP_ID_EXPECTED) {
            return true;
        }
        _last_error = Error::CHIP_NOT_FOUND;
        return false;
    }

    _bus.setAddress(I2C_ADDR_LOW);
    if (_bus.readRegister(REG_CHIP_ID, chip_id, &_last_error) && chip_id == CHIP_ID_EXPECTED) {
        return true;
    }

    _bus.setAddress(I2C_ADDR_HIGH);
    if (_bus.readRegister(REG_CHIP_ID, chip_id, &_last_error) && chip_id == CHIP_ID_EXPECTED) {
        return true;
    }

    _last_error = Error::CHIP_NOT_FOUND;
    return false;
}

bool BMI160xDriver::begin(uint8_t address) {
    _last_error = Error::NONE;

    {
        BMI160xPlatform::ScopedLock guard(_bus.mutex(), 50);
        if (!guard.acquired()) {
            _last_error = Error::MUTEX_TIMEOUT;
            return false;
        }

        if (!_probeChipId(address)) {
            return false;
        }

        // Software reset and wait for OTP calibration reload
        if (!_bus.writeRegister(REG_CMD, CMD_SOFT_RESET, &_last_error)) {
            return false;
        }
        BMI160xPlatform::delayMs(100);

        // Datasheet §3.2.1: soft reset reverts interface back to I2C until CS sees a rising edge
        if (_bus.isSPI()) {
            if (!_bus.wakeSPI()) {
                _last_error = Error::INVALID_PARAMETER;
                return false;
            }
        }

        // Power on accelerometer and gyroscope cores into Normal Mode
        if (!_bus.writeRegister(REG_CMD, CMD_ACC_PM_NORMAL, &_last_error)) {
            return false;
        }
        BMI160xPlatform::delayMs(50);

        if (!_bus.writeRegister(REG_CMD, CMD_GYR_PM_NORMAL, &_last_error)) {
            return false;
        }
        BMI160xPlatform::delayMs(85);
    }

    // Apply clean hardware defaults (±2g, ±250 deg/s, 100 Hz, OSR4)
    _active_bw = FilterBandwidth::OSR4;
    if (!setAccelRange(AccelRange::G_2)) return false;
    if (!setGyroRange(GyroRange::DPS_250)) return false;
    if (!setDataRate(OutputDataRate::HZ_100)) return false;

    _last_error = Error::NONE;
    return true;
}

bool BMI160xDriver::beginSPI(int cs_pin, SPIClass &spi, uint32_t spi_freq) {
    if (cs_pin < 0) {
        _last_error = Error::INVALID_PARAMETER;
        return false;
    }
    _bus.configureSPI(cs_pin, spi, spi_freq);
    return begin(0);
}

#if defined(ESP32) || defined(ESP8266)
bool BMI160xDriver::begin(int sda, int scl, uint32_t frequency, uint8_t address) {
    if (_bus.isSPI() || _bus.wire() == nullptr) {
        _bus.configureI2C(Wire, address != 0 ? address : I2C_ADDR_LOW);
    }

    const bool bus_healthy = _bus.recoverBus(sda, scl);

    _bus.wire()->begin(sda, scl);
    _bus.wire()->setClock(100000); // Conservative 100 kHz for cold boot handshake
    BMI160xPlatform::delayMs(30);

    if (!begin(address)) {
        if (!bus_healthy) {
            _last_error = Error::BUS_STUCK_OR_NO_PULLUP;
        }
        return false;
    }

    if (frequency > 0) {
        _bus.wire()->setClock(frequency);
    }
    return true;
}
#endif

bool BMI160xDriver::readRaw(RawData &out) {
    uint8_t buf[12];
    if (!_bus.readBurst(REG_DATA_GYRO, buf, sizeof(buf), &_last_error, 20)) {
        return false;
    }

    out.gx = unpackInt16LE(buf[0],  buf[1]);
    out.gy = unpackInt16LE(buf[2],  buf[3]);
    out.gz = unpackInt16LE(buf[4],  buf[5]);
    out.ax = unpackInt16LE(buf[6],  buf[7]);
    out.ay = unpackInt16LE(buf[8],  buf[9]);
    out.az = unpackInt16LE(buf[10], buf[11]);

    return true;
}

bool BMI160xDriver::readSensorDeg(SensorData &out) {
    RawData raw;
    if (!readRaw(raw)) {
        return false;
    }

    const float s_ax = static_cast<float>(raw.ax) / _accel_scale;
    const float s_ay = static_cast<float>(raw.ay) / _accel_scale;
    const float s_az = static_cast<float>(raw.az) / _accel_scale;

    const float s_gx = (static_cast<float>(raw.gx) / _gyro_scale) - _bias_gx;
    const float s_gy = (static_cast<float>(raw.gy) / _gyro_scale) - _bias_gy;
    const float s_gz = (static_cast<float>(raw.gz) / _gyro_scale) - _bias_gz;

    out.ax = remapAxisValue(_remap_x, s_ax, s_ay, s_az);
    out.ay = remapAxisValue(_remap_y, s_ax, s_ay, s_az);
    out.az = remapAxisValue(_remap_z, s_ax, s_ay, s_az);

    out.gx = remapAxisValue(_remap_x, s_gx, s_gy, s_gz);
    out.gy = remapAxisValue(_remap_y, s_gx, s_gy, s_gz);
    out.gz = remapAxisValue(_remap_z, s_gx, s_gy, s_gz);

    out.timestamp_us = BMI160xPlatform::microsNow();
    return true;
}

bool BMI160xDriver::readSensor(SensorData &out) {
    if (!readSensorDeg(out)) {
        return false;
    }

    if (_angle_unit == AngleUnit::RADIANS) {
        out.gx *= BMI160xPlatform::DEG_TO_RAD_F;
        out.gy *= BMI160xPlatform::DEG_TO_RAD_F;
        out.gz *= BMI160xPlatform::DEG_TO_RAD_F;
    }
    return true;
}

bool BMI160xDriver::readTemperature(float &temp_c) {
    uint8_t buf[2];
    if (!_bus.readBurst(REG_TEMP_L, buf, sizeof(buf), &_last_error, 20)) {
        return false;
    }

    const int16_t raw_temp = unpackInt16LE(buf[0], buf[1]);
    if (raw_temp == TEMP_INVALID_RAW) {
        _last_error = Error::TEMP_INVALID;
        return false;
    }

    temp_c = TEMP_OFFSET_C + (static_cast<float>(raw_temp) * TEMP_LSB_TO_C);
    _last_error = Error::NONE;
    return true;
}

bool BMI160xDriver::setAccelRange(AccelRange range) {
    uint8_t reg_val = ACC_RANGE_2G;
    switch (range) {
        case AccelRange::G_2:  reg_val = ACC_RANGE_2G;  break;
        case AccelRange::G_4:  reg_val = ACC_RANGE_4G;  break;
        case AccelRange::G_8:  reg_val = ACC_RANGE_8G;  break;
        case AccelRange::G_16: reg_val = ACC_RANGE_16G; break;
        default:
            _last_error = Error::INVALID_PARAMETER;
            return false;
    }

    if (!_bus.writeRegister(REG_ACC_RANGE, reg_val, &_last_error)) {
        return false;
    }
    _accel_scale = BMI160xTypes::accelScaleFor(range);
    return true;
}

bool BMI160xDriver::setAccelRange(uint8_t g) {
    switch (g) {
        case 2:  return setAccelRange(AccelRange::G_2);
        case 4:  return setAccelRange(AccelRange::G_4);
        case 8:  return setAccelRange(AccelRange::G_8);
        case 16: return setAccelRange(AccelRange::G_16);
        default:
            _last_error = Error::INVALID_PARAMETER;
            return false;
    }
}

bool BMI160xDriver::setGyroRange(GyroRange range) {
    uint8_t reg_val = GYR_RANGE_250;
    switch (range) {
        case GyroRange::DPS_125:  reg_val = GYR_RANGE_125;  break;
        case GyroRange::DPS_250:  reg_val = GYR_RANGE_250;  break;
        case GyroRange::DPS_500:  reg_val = GYR_RANGE_500;  break;
        case GyroRange::DPS_1000: reg_val = GYR_RANGE_1000; break;
        case GyroRange::DPS_2000: reg_val = GYR_RANGE_2000; break;
        default:
            _last_error = Error::INVALID_PARAMETER;
            return false;
    }

    if (!_bus.writeRegister(REG_GYR_RANGE, reg_val, &_last_error)) {
        return false;
    }
    _gyro_scale = BMI160xTypes::gyroScaleFor(range);
    return true;
}

bool BMI160xDriver::setGyroRange(uint16_t dps) {
    switch (dps) {
        case 125:  return setGyroRange(GyroRange::DPS_125);
        case 250:  return setGyroRange(GyroRange::DPS_250);
        case 500:  return setGyroRange(GyroRange::DPS_500);
        case 1000: return setGyroRange(GyroRange::DPS_1000);
        case 2000: return setGyroRange(GyroRange::DPS_2000);
        default:
            _last_error = Error::INVALID_PARAMETER;
            return false;
    }
}

bool BMI160xDriver::setDataRate(OutputDataRate odr) {
    return setDataRate(static_cast<uint16_t>(odr));
}

bool BMI160xDriver::setDataRate(uint16_t hz) {
    if (hz == 0) {
        _last_error = Error::INVALID_PARAMETER;
        return false;
    }

    uint8_t  odr_code  = ODR_100HZ;
    uint16_t actual_hz = 100;

    if (hz <= 25)       { odr_code = ODR_25HZ;   actual_hz = 25;   }
    else if (hz <= 50)  { odr_code = ODR_50HZ;   actual_hz = 50;   }
    else if (hz <= 100) { odr_code = ODR_100HZ;  actual_hz = 100;  }
    else if (hz <= 200) { odr_code = ODR_200HZ;  actual_hz = 200;  }
    else if (hz <= 400) { odr_code = ODR_400HZ;  actual_hz = 400;  }
    else if (hz <= 800) { odr_code = ODR_800HZ;  actual_hz = 800;  }
    else                { odr_code = ODR_1600HZ; actual_hz = 1600; }

    const uint8_t reg_val = static_cast<uint8_t>(odr_code | static_cast<uint8_t>(_active_bw));

    BMI160xPlatform::ScopedLock guard(_bus.mutex(), 50);
    if (!guard.acquired()) {
        _last_error = Error::MUTEX_TIMEOUT;
        return false;
    }

    if (!_bus.writeRegister(REG_ACC_CONF, reg_val, &_last_error)) {
        return false;
    }
    if (!_bus.writeRegister(REG_GYR_CONF, reg_val, &_last_error)) {
        return false;
    }

    _active_odr_hz = actual_hz;
    return true;
}

bool BMI160xDriver::setDLPF(FilterBandwidth bw) {
    const FilterBandwidth prev = _active_bw;
    _active_bw = bw;
    if (!setDataRate(_active_odr_hz)) {
        _active_bw = prev;
        return false;
    }
    return true;
}

void BMI160xDriver::setAxisRemap(Axis x_axis, Axis y_axis, Axis z_axis) {
    _remap_x = x_axis;
    _remap_y = y_axis;
    _remap_z = z_axis;
}

bool BMI160xDriver::calibrateGyro(uint16_t samples,
                                  float *mean_ax,
                                  float *mean_ay,
                                  float *mean_az) {
    if (samples == 0) {
        return true;
    }

    float sum_gx = 0.0f;
    float sum_gy = 0.0f;
    float sum_gz = 0.0f;
    float sum_ax = 0.0f;
    float sum_ay = 0.0f;
    float sum_az = 0.0f;

    uint16_t valid = 0;

    // Pace sampling according to active ODR so each sample reflects fresh silicon data
    uint32_t sample_delay_ms = (_active_odr_hz > 0) ? (1000u / _active_odr_hz) : 10u;
    if (sample_delay_ms < 2u)  sample_delay_ms = 2u;
    if (sample_delay_ms > 45u) sample_delay_ms = 45u;

    for (uint16_t i = 0; i < samples; ++i) {
        RawData raw;
        if (readRaw(raw)) {
            sum_gx += static_cast<float>(raw.gx) / _gyro_scale;
            sum_gy += static_cast<float>(raw.gy) / _gyro_scale;
            sum_gz += static_cast<float>(raw.gz) / _gyro_scale;

            sum_ax += static_cast<float>(raw.ax) / _accel_scale;
            sum_ay += static_cast<float>(raw.ay) / _accel_scale;
            sum_az += static_cast<float>(raw.az) / _accel_scale;
            ++valid;
        }
        BMI160xPlatform::delayMs(sample_delay_ms);
    }

    if (valid == 0) {
        return false;
    }

    const float inv_valid = 1.0f / static_cast<float>(valid);
    _bias_gx = sum_gx * inv_valid;
    _bias_gy = sum_gy * inv_valid;
    _bias_gz = sum_gz * inv_valid;

    const float m_ax = sum_ax * inv_valid;
    const float m_ay = sum_ay * inv_valid;
    const float m_az = sum_az * inv_valid;

    if (mean_ax != nullptr) *mean_ax = remapAxisValue(_remap_x, m_ax, m_ay, m_az);
    if (mean_ay != nullptr) *mean_ay = remapAxisValue(_remap_y, m_ax, m_ay, m_az);
    if (mean_az != nullptr) *mean_az = remapAxisValue(_remap_z, m_ax, m_ay, m_az);

    _last_error = Error::NONE;
    return true;
}

void BMI160xDriver::setGyroOffsets(float bx_dps, float by_dps, float bz_dps) {
    _bias_gx = bx_dps;
    _bias_gy = by_dps;
    _bias_gz = bz_dps;
}

void BMI160xDriver::getGyroOffsets(float &bx_dps, float &by_dps, float &bz_dps) const {
    bx_dps = _bias_gx;
    by_dps = _bias_gy;
    bz_dps = _bias_gz;
}

bool BMI160xDriver::isConnected() {
    uint8_t chip_id = 0;
    if (!_bus.readRegister(REG_CHIP_ID, chip_id, &_last_error, 50)) {
        return false;
    }
    return (chip_id == CHIP_ID_EXPECTED);
}

bool BMI160xDriver::softReset() {
    if (!_bus.writeRegister(REG_CMD, CMD_SOFT_RESET, &_last_error, 50)) {
        return false;
    }
    BMI160xPlatform::delayMs(100);
    if (_bus.isSPI()) {
        _bus.wakeSPI();
    }
    return true;
}

bool BMI160xDriver::writeRegister(uint8_t reg, uint8_t value) {
    return _bus.writeRegister(reg, value, &_last_error, 50);
}

bool BMI160xDriver::readRegister(uint8_t reg, uint8_t &value) {
    return _bus.readRegister(reg, value, &_last_error, 50);
}

bool BMI160xDriver::readBurst(uint8_t start_reg, uint8_t *buf, size_t length) {
    return _bus.readBurst(start_reg, buf, length, &_last_error, 20);
}
