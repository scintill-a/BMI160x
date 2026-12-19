#pragma once

#include <stdint.h>

/**
 * @file BMI160x_Types.h
 * @brief Core telemetry data structures, configuration enums, error codes, and pure math helpers.
 */

namespace BMI160xTypes {

    /**
     * @struct RawData
     * @brief Uncalibrated signed 16-bit integer readings directly from registers 0x0C..0x17.
     */
    struct RawData {
        int16_t ax = 0; ///< Raw accelerometer X register value (LSB)
        int16_t ay = 0; ///< Raw accelerometer Y register value (LSB)
        int16_t az = 0; ///< Raw accelerometer Z register value (LSB)
        int16_t gx = 0; ///< Raw gyroscope X register value (LSB)
        int16_t gy = 0; ///< Raw gyroscope Y register value (LSB)
        int16_t gz = 0; ///< Raw gyroscope Z register value (LSB)
    };

    /**
     * @struct SensorData
     * @brief Calibrated, remapped physical accelerometer and gyroscope measurements (no fusion).
     */
    struct SensorData {
        float ax = 0.0f;          ///< Linear acceleration along X-axis (g, 1g ≈ 9.80665 m/s²)
        float ay = 0.0f;          ///< Linear acceleration along Y-axis (g)
        float az = 0.0f;          ///< Linear acceleration along Z-axis (g)
        float gx = 0.0f;          ///< Angular velocity around X-axis (deg/s or rad/s)
        float gy = 0.0f;          ///< Angular velocity around Y-axis (deg/s or rad/s)
        float gz = 0.0f;          ///< Angular velocity around Z-axis (deg/s or rad/s)
        uint32_t timestamp_us = 0; ///< Monotonic micros() capture timestamp
    };

    /**
     * @struct Orientation
     * @brief Attitude estimate expressed as Euler angles and Hamilton unit quaternion.
     */
    struct Orientation {
        float pitch = 0.0f; ///< Pitch angle around lateral Y-axis (deg or rad)
        float roll  = 0.0f; ///< Roll angle around longitudinal X-axis (deg or rad)
        float yaw   = 0.0f; ///< Yaw angle around vertical Z-axis (deg or rad)
        float qw    = 1.0f; ///< Quaternion scalar W component
        float qx    = 0.0f; ///< Quaternion vector X component
        float qy    = 0.0f; ///< Quaternion vector Y component
        float qz    = 0.0f; ///< Quaternion vector Z component
    };

    /**
     * @struct Motion
     * @brief Combined calibrated IMU readings and fused orientation packet.
     */
    struct Motion {
        float ax = 0.0f;           ///< Linear acceleration along X-axis (g)
        float ay = 0.0f;           ///< Linear acceleration along Y-axis (g)
        float az = 0.0f;           ///< Linear acceleration along Z-axis (g)
        float gx = 0.0f;           ///< Angular velocity around X-axis (deg/s or rad/s)
        float gy = 0.0f;           ///< Angular velocity around Y-axis (deg/s or rad/s)
        float gz = 0.0f;           ///< Angular velocity around Z-axis (deg/s or rad/s)
        float pitch = 0.0f;        ///< Pitch angle (deg or rad)
        float roll  = 0.0f;        ///< Roll angle (deg or rad)
        float yaw   = 0.0f;        ///< Yaw angle (deg or rad)
        float qw    = 1.0f;        ///< Unit quaternion W component
        float qx    = 0.0f;        ///< Unit quaternion X component
        float qy    = 0.0f;        ///< Unit quaternion Y component
        float qz    = 0.0f;        ///< Unit quaternion Z component
        uint32_t timestamp_us = 0; ///< Monotonic micros() capture timestamp
    };

    /**
     * @enum AccelRange
     * @brief Full-scale accelerometer measurement ranges.
     */
    enum class AccelRange : uint8_t {
        G_2  = 2,  ///< ±2g  (16384 LSB/g)
        G_4  = 4,  ///< ±4g  (8192 LSB/g)
        G_8  = 8,  ///< ±8g  (4096 LSB/g)
        G_16 = 16  ///< ±16g (2048 LSB/g)
    };

    /**
     * @enum GyroRange
     * @brief Full-scale gyroscope angular velocity ranges.
     */
    enum class GyroRange : uint16_t {
        DPS_125  = 125,  ///< ±125 deg/s  (262.4 LSB/(deg/s))
        DPS_250  = 250,  ///< ±250 deg/s  (131.2 LSB/(deg/s))
        DPS_500  = 500,  ///< ±500 deg/s  (65.6 LSB/(deg/s))
        DPS_1000 = 1000, ///< ±1000 deg/s (32.8 LSB/(deg/s))
        DPS_2000 = 2000  ///< ±2000 deg/s (16.4 LSB/(deg/s))
    };

    /**
     * @enum OutputDataRate
     * @brief Supported synchronized Output Data Rates (ODR) for accel and gyro.
     */
    enum class OutputDataRate : uint16_t {
        HZ_25   = 25,
        HZ_50   = 50,
        HZ_100  = 100,
        HZ_200  = 200,
        HZ_400  = 400,
        HZ_800  = 800,
        HZ_1600 = 1600
    };

    /**
     * @enum FilterBandwidth
     * @brief On-chip Digital Low-Pass Filter (DLPF) oversampling modes.
     */
    enum class FilterBandwidth : uint8_t {
        OSR4   = 0x00, ///< 4x oversampling (strongest anti-aliasing)
        OSR2   = 0x10, ///< 2x oversampling
        NORMAL = 0x20  ///< Normal mode (no oversampling, widest bandwidth)
    };

    /**
     * @enum FusionMode
     * @brief Orientation estimation filter algorithm.
     */
    enum class FusionMode : uint8_t {
        COMPLEMENTARY = 0, ///< Lightweight tilt + gyro integration filter (default)
        MADGWICK      = 1  ///< 6-DOF quaternion gradient-descent AHRS filter
    };

    /**
     * @enum AngleUnit
     * @brief Output unit for angular velocity and Euler orientation angles.
     */
    enum class AngleUnit : uint8_t {
        DEGREES = 0, ///< Degrees (°) and degrees/second (deg/s)
        RADIANS = 1  ///< Radians (rad) and radians/second (rad/s)
    };

    /**
     * @enum Axis
     * @brief Signed sensor axis selector for body-frame coordinate remapping.
     */
    enum class Axis : int8_t {
        POS_X =  1,
        NEG_X = -1,
        POS_Y =  2,
        NEG_Y = -2,
        POS_Z =  3,
        NEG_Z = -3
    };

    /**
     * @enum BusType
     * @brief Physical communication bus selected for the BMI160 sensor.
     */
    enum class BusType : uint8_t {
        I2C = 0, ///< 2-wire I2C via TwoWire (default)
        SPI = 1  ///< 4-wire SPI via SPIClass (up to 10 MHz)
    };

    /**
     * @enum Error
     * @brief Structured diagnostic error codes returned by driver operations.
     */
    enum class Error : uint8_t {
        NONE = 0,               ///< Operation succeeded
        BUS_STUCK_OR_NO_PULLUP, ///< SDA/SCL held LOW or missing pull-up resistors
        CHIP_NOT_FOUND,         ///< Chip ID 0xD1 not found at probed I2C address(es)
        I2C_WRITE_FAILED,       ///< I2C register write was NACKed or failed
        I2C_READ_FAILED,        ///< I2C register/burst read failed or returned fewer bytes
        INVALID_PARAMETER,      ///< Unsupported range, ODR, or null buffer supplied
        MUTEX_TIMEOUT,          ///< FreeRTOS bus mutex acquisition timed out
        TEMP_INVALID            ///< Die temperature register returned invalid sentinel (0x8000)
    };

    /**
     * @brief Converts an Error code to a concise, human-readable string.
     */
    inline const char *errorToString(Error err) {
        switch (err) {
            case Error::NONE:                   return "OK";
            case Error::BUS_STUCK_OR_NO_PULLUP: return "I2C bus stuck LOW or missing pull-ups";
            case Error::CHIP_NOT_FOUND:         return "BMI160 chip ID (0xD1) not detected";
            case Error::I2C_WRITE_FAILED:       return "I2C register write failed (NACK)";
            case Error::I2C_READ_FAILED:        return "I2C register read failed";
            case Error::INVALID_PARAMETER:      return "Invalid parameter value";
            case Error::MUTEX_TIMEOUT:          return "Bus mutex acquisition timed out";
            case Error::TEMP_INVALID:           return "Temperature reading invalid (0x8000)";
            default:                            return "Unknown error";
        }
    }

    /**
     * @brief Unpacks a little-endian signed 16-bit register pair (LSB first, MSB second).
     */
    inline int16_t unpackInt16LE(uint8_t lsb, uint8_t msb) {
        return static_cast<int16_t>((static_cast<uint16_t>(msb) << 8) | static_cast<uint16_t>(lsb));
    }

    /**
     * @brief Maps a sensor-frame vector component onto a target body-frame axis.
     */
    inline float remapAxisValue(Axis axis, float x, float y, float z) {
        switch (axis) {
            case Axis::POS_X: return  x;
            case Axis::NEG_X: return -x;
            case Axis::POS_Y: return  y;
            case Axis::NEG_Y: return -y;
            case Axis::POS_Z: return  z;
            case Axis::NEG_Z: return -z;
            default:          return  x;
        }
    }

    /**
     * @brief Returns accelerometer LSB/g sensitivity for a given full-scale range.
     */
    inline float accelScaleFor(AccelRange range) {
        switch (range) {
            case AccelRange::G_2:  return 16384.0f;
            case AccelRange::G_4:  return 8192.0f;
            case AccelRange::G_8:  return 4096.0f;
            case AccelRange::G_16: return 2048.0f;
            default:               return 16384.0f;
        }
    }

    /**
     * @brief Returns gyroscope LSB/(deg/s) sensitivity for a given full-scale range.
     */
    inline float gyroScaleFor(GyroRange range) {
        switch (range) {
            case GyroRange::DPS_125:  return 262.4f;
            case GyroRange::DPS_250:  return 131.2f;
            case GyroRange::DPS_500:  return 65.6f;
            case GyroRange::DPS_1000: return 32.8f;
            case GyroRange::DPS_2000: return 16.4f;
            default:                  return 131.2f;
        }
    }

} // namespace BMI160xTypes
