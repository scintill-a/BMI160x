#include "BMI160x_Fusion.h"

using BMI160xPlatform::DEG_TO_RAD_F;
using BMI160xPlatform::RAD_TO_DEG_F;

void BMI160xFusion::setMode(FusionMode mode) {
    _mode = mode;
    reset();
}

void BMI160xFusion::setComplementaryAlpha(float alpha) {
    if (alpha >= 0.0f && alpha <= 1.0f) {
        _alpha = alpha;
    }
}

void BMI160xFusion::setMadgwickBeta(float beta) {
    if (beta >= 0.0f) {
        _beta = beta;
    }
}

void BMI160xFusion::setZUPT(bool enable, float threshold_dps) {
    _zupt_enabled = enable;
    if (threshold_dps >= 0.0f) {
        _zupt_threshold_dps = threshold_dps;
    }
}

void BMI160xFusion::invertPitch(bool invert) {
    if (_invert_pitch != invert) {
        _invert_pitch = invert;
        _tare_pitch   = -_tare_pitch;
    }
}

void BMI160xFusion::invertRoll(bool invert) {
    if (_invert_roll != invert) {
        _invert_roll = invert;
        _tare_roll   = -_tare_roll;
    }
}

void BMI160xFusion::invertYaw(bool invert) {
    if (_invert_yaw != invert) {
        _invert_yaw = invert;
        _tare_yaw   = -_tare_yaw;
    }
}

void BMI160xFusion::tare() {
    _tare_pitch = _invert_pitch ? -_pitch : _pitch;
    _tare_roll  = _invert_roll  ? -_roll  : _roll;
    _tare_yaw   = _invert_yaw   ? -_yaw   : _yaw;
}

void BMI160xFusion::setTare(float pitch_offset, float roll_offset, float yaw_offset) {
    if (_angle_unit == AngleUnit::RADIANS) {
        pitch_offset *= RAD_TO_DEG_F;
        roll_offset  *= RAD_TO_DEG_F;
        yaw_offset   *= RAD_TO_DEG_F;
    }
    _tare_pitch = pitch_offset;
    _tare_roll  = roll_offset;
    _tare_yaw   = yaw_offset;
}

void BMI160xFusion::getTare(float &pitch_offset, float &roll_offset, float &yaw_offset) const {
    if (_angle_unit == AngleUnit::RADIANS) {
        pitch_offset = _tare_pitch * DEG_TO_RAD_F;
        roll_offset  = _tare_roll  * DEG_TO_RAD_F;
        yaw_offset   = _tare_yaw   * DEG_TO_RAD_F;
    } else {
        pitch_offset = _tare_pitch;
        roll_offset  = _tare_roll;
        yaw_offset   = _tare_yaw;
    }
}

void BMI160xFusion::resetTare() {
    _tare_pitch = 0.0f;
    _tare_roll  = 0.0f;
    _tare_yaw   = 0.0f;
}

void BMI160xFusion::getRawOrientation(float &raw_pitch, float &raw_roll, float &raw_yaw) const {
    if (_angle_unit == AngleUnit::RADIANS) {
        raw_pitch = _pitch * DEG_TO_RAD_F;
        raw_roll  = _roll  * DEG_TO_RAD_F;
        raw_yaw   = _yaw   * DEG_TO_RAD_F;
    } else {
        raw_pitch = _pitch;
        raw_roll  = _roll;
        raw_yaw   = _yaw;
    }
}

void BMI160xFusion::reset() {
    _pitch = 0.0f;
    _roll  = 0.0f;
    _yaw   = 0.0f;

    _q0 = 1.0f;
    _q1 = 0.0f;
    _q2 = 0.0f;
    _q3 = 0.0f;

    _last_update_us = 0;
    _has_prev_time  = false;
}

bool BMI160xFusion::alignToGravity(float ax, float ay, float az) {
    const float a_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (a_norm <= 0.5f) {
        return false;
    }

    const float pitch_rad = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float roll_rad  = atan2f(ay, az);

    _pitch = pitch_rad * RAD_TO_DEG_F;
    _roll  = roll_rad  * RAD_TO_DEG_F;
    _yaw   = 0.0f;

    const float cr = cosf(roll_rad * 0.5f);
    const float sr = sinf(roll_rad * 0.5f);
    const float cp = cosf(pitch_rad * 0.5f);
    const float sp = sinf(pitch_rad * 0.5f);

    _q0 =  cr * cp;
    _q1 =  sr * cp;
    _q2 =  cr * sp;
    _q3 = -sr * sp;

    return true;
}

BMI160xFusion::Orientation BMI160xFusion::update(float ax, float ay, float az,
                                                 float gx_dps, float gy_dps, float gz_dps,
                                                 float dt_sec) {
    if (dt_sec <= 0.0f || dt_sec > 0.2f) {
        dt_sec = 0.01f;
    }

    // Zero-Velocity Update (ZUPT): clamp subtle gyro noise when sensor is stationary
    if (_zupt_enabled) {
        const float a_mag = sqrtf(ax * ax + ay * ay + az * az);
        if (a_mag >= 0.90f && a_mag <= 1.10f &&
            fabsf(gx_dps) < _zupt_threshold_dps &&
            fabsf(gy_dps) < _zupt_threshold_dps &&
            fabsf(gz_dps) < _zupt_threshold_dps) {
            gx_dps = 0.0f;
            gy_dps = 0.0f;
            gz_dps = 0.0f;
        }
    }

    if (_mode == FusionMode::MADGWICK) {
        _stepMadgwick(ax, ay, az, gx_dps, gy_dps, gz_dps, dt_sec);
    } else {
        _stepComplementary(ax, ay, az, gx_dps, gy_dps, gz_dps, dt_sec);
    }

    return getOrientation();
}

BMI160xFusion::Orientation BMI160xFusion::updateWithTimestamp(float ax, float ay, float az,
                                                              float gx_dps, float gy_dps, float gz_dps,
                                                              uint32_t now_us) {
    if (!_has_prev_time) {
        _last_update_us = now_us;
        _has_prev_time  = true;
        return getOrientation();
    }

    // Unsigned subtraction handles 32-bit micros() wraparound cleanly
    const uint32_t dt_us = now_us - _last_update_us;
    _last_update_us = now_us;

    const float dt_sec = static_cast<float>(dt_us) * 1e-6f;
    return update(ax, ay, az, gx_dps, gy_dps, gz_dps, dt_sec);
}

BMI160xFusion::Orientation BMI160xFusion::getOrientation() const {
    Orientation out;

    const float user_pitch = _invert_pitch ? -_pitch : _pitch;
    const float user_roll  = _invert_roll  ? -_roll  : _roll;
    const float user_yaw   = _invert_yaw   ? -_yaw   : _yaw;

    out.pitch = user_pitch - _tare_pitch;
    out.roll  = user_roll  - _tare_roll;
    out.yaw   = user_yaw   - _tare_yaw;

    if (_angle_unit == AngleUnit::RADIANS) {
        out.pitch *= DEG_TO_RAD_F;
        out.roll  *= DEG_TO_RAD_F;
        out.yaw   *= DEG_TO_RAD_F;
    }

    out.qw = _q0;
    out.qx = _q1;
    out.qy = _q2;
    out.qz = _q3;

    return out;
}

void BMI160xFusion::_stepComplementary(float ax, float ay, float az,
                                       float gx_dps, float gy_dps, float gz_dps,
                                       float dt) {
    const float a_norm = sqrtf(ax * ax + ay * ay + az * az);
    float alpha = _alpha;

    if (a_norm <= 0.05f) {
        alpha = 1.0f;
    } else if (_dynamic_accel_rejection) {
        const float err = fabsf(a_norm - 1.0f);
        if (err > 0.25f) {
            alpha = 1.0f; // Pure gyro integration during heavy linear shock
        } else if (err > 0.10f) {
            const float factor = (err - 0.10f) / 0.15f;
            alpha = _alpha + (1.0f - _alpha) * factor;
        }
    }

    if (alpha < 1.0f) {
        const float pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
        const float roll_acc  = atan2f(ay, az) * RAD_TO_DEG_F;

        float roll_diff = roll_acc - _roll;
        while (roll_diff >  180.0f) roll_diff -= 360.0f;
        while (roll_diff < -180.0f) roll_diff += 360.0f;

        _pitch = alpha * (_pitch + gy_dps * dt) + (1.0f - alpha) * pitch_acc;
        _roll  = alpha * (_roll  + gx_dps * dt) + (1.0f - alpha) * (_roll + roll_diff);
    } else {
        _pitch += gy_dps * dt;
        _roll  += gx_dps * dt;
    }
    while (_roll >  180.0f) _roll -= 360.0f;
    while (_roll < -180.0f) _roll += 360.0f;
    _yaw += gz_dps * dt;

    // Synthesize matching unit quaternion from Euler angles
    const float half_r = _roll  * 0.5f * DEG_TO_RAD_F;
    const float half_p = _pitch * 0.5f * DEG_TO_RAD_F;
    const float half_y = _yaw   * 0.5f * DEG_TO_RAD_F;

    const float cr = cosf(half_r);
    const float sr = sinf(half_r);
    const float cp = cosf(half_p);
    const float sp = sinf(half_p);
    const float cy = cosf(half_y);
    const float sy = sinf(half_y);

    _q0 = cr * cp * cy + sr * sp * sy;
    _q1 = sr * cp * cy - cr * sp * sy;
    _q2 = cr * sp * cy + sr * cp * sy;
    _q3 = cr * cp * sy - sr * sp * cy;
}

void BMI160xFusion::_stepMadgwick(float ax, float ay, float az,
                                  float gx_dps, float gy_dps, float gz_dps,
                                  float dt) {
    const float gx = gx_dps * DEG_TO_RAD_F;
    const float gy = gy_dps * DEG_TO_RAD_F;
    const float gz = gz_dps * DEG_TO_RAD_F;

    float qDot1 = 0.5f * (-_q1 * gx - _q2 * gy - _q3 * gz);
    float qDot2 = 0.5f * ( _q0 * gx + _q2 * gz - _q3 * gy);
    float qDot3 = 0.5f * ( _q0 * gy - _q1 * gz + _q3 * gx);
    float qDot4 = 0.5f * ( _q0 * gz + _q1 * gy - _q2 * gx);

    const float a_norm = sqrtf(ax * ax + ay * ay + az * az);
    bool use_accel = (a_norm > 0.05f);

    float beta = _beta;
    if (_dynamic_accel_rejection && use_accel) {
        const float err = fabsf(a_norm - 1.0f);
        const float gyro_mag_dps = sqrtf(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps);

        if (err > 0.25f) {
            use_accel = false;
        } else if (err > 0.10f) {
            const float factor = 1.0f - ((err - 0.10f) / 0.15f);
            beta *= factor;
        } else if (err < 0.05f && gyro_mag_dps < 3.0f) {
            beta = 0.45f; // Fast static convergence when motionless
        }
    }

    if (use_accel) {
        const float inv_a = 1.0f / a_norm;
        ax *= inv_a;
        ay *= inv_a;
        az *= inv_a;

        const float _2q0 = 2.0f * _q0;
        const float _2q1 = 2.0f * _q1;
        const float _2q2 = 2.0f * _q2;
        const float _2q3 = 2.0f * _q3;
        const float _4q0 = 4.0f * _q0;
        const float _4q1 = 4.0f * _q1;
        const float _4q2 = 4.0f * _q2;
        const float _8q1 = 8.0f * _q1;
        const float _8q2 = 8.0f * _q2;
        const float q0q0 = _q0 * _q0;
        const float q1q1 = _q1 * _q1;
        const float q2q2 = _q2 * _q2;
        const float q3q3 = _q3 * _q3;

        float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        float s1 = _8q1 * q1q1 + _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * _q1 - _2q0 * ay - _4q1 + _8q1 * q2q2 + _4q1 * az;
        float s2 = 4.0f * q0q0 * _q2 + _2q0 * ax + _8q2 * q2q2 + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _4q2 * az;
        float s3 = 4.0f * q1q1 * _q3 - _2q1 * ax + 4.0f * q2q2 * _q3 - _2q2 * ay;

        const float s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
        if (s_norm_sq > 1e-10f) {
            const float inv_s = 1.0f / sqrtf(s_norm_sq);
            s0 *= inv_s;
            s1 *= inv_s;
            s2 *= inv_s;
            s3 *= inv_s;

            qDot1 -= beta * s0;
            qDot2 -= beta * s1;
            qDot3 -= beta * s2;
            qDot4 -= beta * s3;
        }
    }

    _q0 += qDot1 * dt;
    _q1 += qDot2 * dt;
    _q2 += qDot3 * dt;
    _q3 += qDot4 * dt;

    const float q_norm_sq = _q0 * _q0 + _q1 * _q1 + _q2 * _q2 + _q3 * _q3;
    if (q_norm_sq > 1e-10f) {
        const float inv_q = 1.0f / sqrtf(q_norm_sq);
        _q0 *= inv_q;
        _q1 *= inv_q;
        _q2 *= inv_q;
        _q3 *= inv_q;
    }

    float sin_p = 2.0f * (_q1 * _q3 - _q0 * _q2);
    if (sin_p >  1.0f) sin_p =  1.0f;
    if (sin_p < -1.0f) sin_p = -1.0f;

    _pitch = -asinf(sin_p) * RAD_TO_DEG_F;
    _roll  =  atan2f(2.0f * (_q0 * _q1 + _q2 * _q3), _q0 * _q0 - _q1 * _q1 - _q2 * _q2 + _q3 * _q3) * RAD_TO_DEG_F;
    _yaw   =  atan2f(2.0f * (_q1 * _q2 + _q0 * _q3), _q0 * _q0 + _q1 * _q1 - _q2 * _q2 - _q3 * _q3) * RAD_TO_DEG_F;
}
