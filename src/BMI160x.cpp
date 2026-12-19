#include "BMI160x.h"

BMI160x::BMI160x(TwoWire &wire) : _driver(wire) {}

BMI160x::BMI160x(int cs_pin, SPIClass &spi, uint32_t spi_freq)
    : _driver(cs_pin, spi, spi_freq) {}

bool BMI160x::begin(uint8_t address) {
    if (!_driver.begin(address)) {
        return false;
    }
    resetOrientation();
    return true;
}

bool BMI160x::beginSPI(int cs_pin, SPIClass &spi, uint32_t spi_freq) {
    if (!_driver.beginSPI(cs_pin, spi, spi_freq)) {
        return false;
    }
    resetOrientation();
    return true;
}

#if defined(ESP32) || defined(ESP8266)
bool BMI160x::begin(int sda, int scl, uint32_t frequency, uint8_t address) {
    if (!_driver.begin(sda, scl, frequency, address)) {
        return false;
    }
    resetOrientation();
    return true;
}
#endif

bool BMI160x::readRaw(RawData &out) {
    return _driver.readRaw(out);
}

bool BMI160x::readSensor(SensorData &out) {
    if (!_driver.readSensor(out)) {
        return false;
    }
    _last_sensor = out;
    return true;
}

bool BMI160x::readMotion(Motion &out) {
    SensorData deg_data;
    if (!_driver.readSensorDeg(deg_data)) {
        return false;
    }

    const Orientation orient = _fusion.updateWithTimestamp(
        deg_data.ax, deg_data.ay, deg_data.az,
        deg_data.gx, deg_data.gy, deg_data.gz,
        deg_data.timestamp_us
    );

    float gx_out = deg_data.gx;
    float gy_out = deg_data.gy;
    float gz_out = deg_data.gz;
    if (_driver.getAngleUnit() == AngleUnit::RADIANS) {
        gx_out *= BMI160xPlatform::DEG_TO_RAD_F;
        gy_out *= BMI160xPlatform::DEG_TO_RAD_F;
        gz_out *= BMI160xPlatform::DEG_TO_RAD_F;
    }

    _last_sensor.ax           = deg_data.ax;
    _last_sensor.ay           = deg_data.ay;
    _last_sensor.az           = deg_data.az;
    _last_sensor.gx           = gx_out;
    _last_sensor.gy           = gy_out;
    _last_sensor.gz           = gz_out;
    _last_sensor.timestamp_us = deg_data.timestamp_us;

    out.ax           = deg_data.ax;
    out.ay           = deg_data.ay;
    out.az           = deg_data.az;
    out.gx           = gx_out;
    out.gy           = gy_out;
    out.gz           = gz_out;
    out.pitch        = orient.pitch;
    out.roll         = orient.roll;
    out.yaw          = orient.yaw;
    out.qw           = orient.qw;
    out.qx           = orient.qx;
    out.qy           = orient.qy;
    out.qz           = orient.qz;
    out.timestamp_us = deg_data.timestamp_us;

    _last_motion = out;
    return true;
}

bool BMI160x::readTemperature(float &temp_c) {
    return _driver.readTemperature(temp_c);
}

void BMI160x::setAngleUnit(AngleUnit unit) {
    const AngleUnit prev = _driver.getAngleUnit();
    _driver.setAngleUnit(unit);
    _fusion.setAngleUnit(unit);
    if (prev != unit) {
        const float scale = (unit == AngleUnit::RADIANS)
                                ? BMI160xPlatform::DEG_TO_RAD_F
                                : BMI160xPlatform::RAD_TO_DEG_F;
        _last_sensor.gx *= scale;
        _last_sensor.gy *= scale;
        _last_sensor.gz *= scale;
        _last_motion.gx *= scale;
        _last_motion.gy *= scale;
        _last_motion.gz *= scale;
    }
    _syncCachedOrientation();
}

void BMI160x::setFusionMode(FusionMode mode) {
    _fusion.setMode(mode);
    resetOrientation();
}

void BMI160x::resetOrientation() {
    _fusion.reset();

    SensorData s;
    if (_driver.readSensorDeg(s)) {
        _fusion.alignToGravity(s.ax, s.ay, s.az);
        _last_sensor.ax = s.ax;
        _last_sensor.ay = s.ay;
        _last_sensor.az = s.az;
        _last_motion.ax = s.ax;
        _last_motion.ay = s.ay;
        _last_motion.az = s.az;
    }
    _syncCachedOrientation();
}

void BMI160x::setAxisRemap(Axis x_axis, Axis y_axis, Axis z_axis) {
    _driver.setAxisRemap(x_axis, y_axis, z_axis);
    resetOrientation();
}

void BMI160x::invertPitch(bool invert) {
    _fusion.invertPitch(invert);
    _syncCachedOrientation();
}

void BMI160x::invertRoll(bool invert) {
    _fusion.invertRoll(invert);
    _syncCachedOrientation();
}

void BMI160x::invertYaw(bool invert) {
    _fusion.invertYaw(invert);
    _syncCachedOrientation();
}

void BMI160x::tare() {
    _fusion.tare();
    _syncCachedOrientation();
}

void BMI160x::setTare(float pitch_offset, float roll_offset, float yaw_offset) {
    _fusion.setTare(pitch_offset, roll_offset, yaw_offset);
    _syncCachedOrientation();
}

void BMI160x::getTare(float &pitch_offset, float &roll_offset, float &yaw_offset) const {
    _fusion.getTare(pitch_offset, roll_offset, yaw_offset);
}

void BMI160x::getRawOrientation(float &raw_pitch, float &raw_roll, float &raw_yaw) const {
    _fusion.getRawOrientation(raw_pitch, raw_roll, raw_yaw);
}

void BMI160x::resetTare() {
    _fusion.resetTare();
    _syncCachedOrientation();
}

bool BMI160x::calibrate(uint16_t samples) {
    if (samples == 0) {
        resetOrientation();
        return true;
    }

    float mean_ax = 0.0f;
    float mean_ay = 0.0f;
    float mean_az = 0.0f;
    if (!_driver.calibrateGyro(samples, &mean_ax, &mean_ay, &mean_az)) {
        resetOrientation();
        return false;
    }

    _fusion.reset();
    _fusion.alignToGravity(mean_ax, mean_ay, mean_az);

    const uint32_t now_us = BMI160xPlatform::microsNow();
    _last_sensor.ax           = mean_ax;
    _last_sensor.ay           = mean_ay;
    _last_sensor.az           = mean_az;
    _last_sensor.gx           = 0.0f;
    _last_sensor.gy           = 0.0f;
    _last_sensor.gz           = 0.0f;
    _last_sensor.timestamp_us = now_us;

    _last_motion.ax           = mean_ax;
    _last_motion.ay           = mean_ay;
    _last_motion.az           = mean_az;
    _last_motion.gx           = 0.0f;
    _last_motion.gy           = 0.0f;
    _last_motion.gz           = 0.0f;
    _last_motion.timestamp_us = now_us;

    _syncCachedOrientation();
    return true;
}

void BMI160x::_syncCachedOrientation() {
    const Orientation orient = _fusion.getOrientation();
    _last_motion.pitch = orient.pitch;
    _last_motion.roll  = orient.roll;
    _last_motion.yaw   = orient.yaw;
    _last_motion.qw    = orient.qw;
    _last_motion.qx    = orient.qx;
    _last_motion.qy    = orient.qy;
    _last_motion.qz    = orient.qz;
}
