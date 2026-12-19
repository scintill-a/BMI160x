#pragma once

#include "BMI160x_Platform.h"
#include "BMI160x_Types.h"

/**
 * @file BMI160x_Fusion.h
 * @brief Hardware-agnostic 6-DOF orientation fusion (Complementary & Madgwick AHRS).
 *
 * Pure single-precision C++ math with zero I2C or MCU dependencies.
 * Defaults to the lightweight Complementary filter for cross-MCU performance.
 */

class BMI160xFusion {
public:
    using FusionMode  = BMI160xTypes::FusionMode;
    using AngleUnit   = BMI160xTypes::AngleUnit;
    using Orientation = BMI160xTypes::Orientation;

    BMI160xFusion() = default;

    // Algorithm & Tuning
    void setMode(FusionMode mode);
    FusionMode getMode() const { return _mode; }

    void setComplementaryAlpha(float alpha = 0.98f);
    float getComplementaryAlpha() const { return _alpha; }

    void setMadgwickBeta(float beta = 0.10f);
    float getMadgwickBeta() const { return _beta; }

    void setDynamicAccelRejection(bool enable) { _dynamic_accel_rejection = enable; }
    bool isDynamicAccelRejectionEnabled() const { return _dynamic_accel_rejection; }

    void setZUPT(bool enable, float threshold_dps = 0.35f);
    bool isZUPTEnabled() const { return _zupt_enabled; }
    float getZUPTThreshold() const { return _zupt_threshold_dps; }

    void setAngleUnit(AngleUnit unit) { _angle_unit = unit; }
    AngleUnit getAngleUnit() const { return _angle_unit; }

    // Axis Sign Inversion & Tare Reference
    void invertPitch(bool invert = true);
    void invertRoll(bool invert = true);
    void invertYaw(bool invert = true);

    bool isPitchInverted() const { return _invert_pitch; }
    bool isRollInverted() const  { return _invert_roll; }
    bool isYawInverted() const   { return _invert_yaw; }

    void tare();
    void setTare(float pitch_offset, float roll_offset, float yaw_offset);
    void getTare(float &pitch_offset, float &roll_offset, float &yaw_offset) const;
    void resetTare();

    /**
     * @brief Reads un-inverted, un-tared internal attitude angles (in active AngleUnit).
     */
    void getRawOrientation(float &raw_pitch, float &raw_roll, float &raw_yaw) const;

    /**
     * @brief Resets angles to 0, quaternion to identity [1, 0, 0, 0], and clears previous timestamp.
     */
    void reset();

    /**
     * @brief Initializes pitch, roll, and quaternion directly from a gravity acceleration vector (in g).
     * @return true if gravity vector magnitude was valid (> 0.5g) and attitude was aligned.
     */
    bool alignToGravity(float ax, float ay, float az);

    /**
     * @brief Advances the active orientation filter by an explicit delta-time dt_sec (seconds).
     * @param ax, ay, az Linear acceleration in g.
     * @param gx_dps, gy_dps, gz_dps Angular velocity in deg/s.
     * @param dt_sec Elapsed time since previous update in seconds.
     * @return Updated, inverted, tared Orientation in the configured AngleUnit.
     */
    Orientation update(float ax, float ay, float az,
                       float gx_dps, float gy_dps, float gz_dps,
                       float dt_sec);

    /**
     * @brief Advances the filter using a monotonic 32-bit microsecond timestamp (rollover-safe).
     */
    Orientation updateWithTimestamp(float ax, float ay, float az,
                                    float gx_dps, float gy_dps, float gz_dps,
                                    uint32_t now_us);

    /**
     * @brief Computes current user-facing Orientation (with inversion, tare, and AngleUnit applied).
     */
    Orientation getOrientation() const;

private:
    FusionMode _mode        = FusionMode::COMPLEMENTARY;
    AngleUnit  _angle_unit  = AngleUnit::DEGREES;

    float _alpha = 0.98f;
    float _beta  = 0.10f;

    bool  _dynamic_accel_rejection = true;
    bool  _zupt_enabled            = true;
    float _zupt_threshold_dps      = 0.35f;

    // Internal Euler state (always stored in degrees)
    float _pitch = 0.0f;
    float _roll  = 0.0f;
    float _yaw   = 0.0f;

    // Internal Hamilton unit quaternion [w, x, y, z]
    float _q0 = 1.0f;
    float _q1 = 0.0f;
    float _q2 = 0.0f;
    float _q3 = 0.0f;

    // Inversion flags & tare offsets (stored in degrees)
    bool  _invert_pitch = false;
    bool  _invert_roll  = false;
    bool  _invert_yaw   = false;
    float _tare_pitch   = 0.0f;
    float _tare_roll    = 0.0f;
    float _tare_yaw     = 0.0f;

    // Rollover-safe timestamp state
    uint32_t _last_update_us = 0;
    bool     _has_prev_time  = false;

    void _stepComplementary(float ax, float ay, float az,
                            float gx_dps, float gy_dps, float gz_dps,
                            float dt);
    void _stepMadgwick(float ax, float ay, float az,
                       float gx_dps, float gy_dps, float gz_dps,
                       float dt);
};
