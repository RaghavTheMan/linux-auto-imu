// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/attitude_filter.hpp"

#include <cmath>

namespace auto_imu {

double clamp_dt(double dt_sec, bool* was_clamped) noexcept {
    bool clamped = false;
    if (!std::isfinite(dt_sec)) {
        dt_sec = kMinDtSec;
        clamped = true;
    } else if (dt_sec < kMinDtSec) {
        dt_sec = kMinDtSec;
        clamped = true;
    } else if (dt_sec > kMaxDtSec) {
        dt_sec = kMaxDtSec;
        clamped = true;
    }
    if (was_clamped != nullptr) {
        *was_clamped = clamped;
    }
    return dt_sec;
}

double compute_clamped_dt(uint64_t prev_ts_ns,
                          uint64_t cur_ts_ns,
                          double nominal_dt_sec,
                          bool* was_clamped) noexcept {
    if (prev_ts_ns == 0U) {
        return clamp_dt(nominal_dt_sec, was_clamped);
    }
    if (cur_ts_ns <= prev_ts_ns) {
        const double fallback = clamp_dt(nominal_dt_sec, nullptr);
        if (was_clamped != nullptr) {
            *was_clamped = true;
        }
        return fallback;
    }
    const double raw_dt =
        static_cast<double>(cur_ts_ns - prev_ts_ns) * 1e-9;
    return clamp_dt(raw_dt, was_clamped);
}

bool accel_to_roll_pitch_deg(const double accel_g[3],
                             double& roll_deg,
                             double& pitch_deg) noexcept {
    const double ax = accel_g[0];
    const double ay = accel_g[1];
    const double az = accel_g[2];
    const double norm_sq = ax * ax + ay * ay + az * az;
    if (!std::isfinite(norm_sq) || norm_sq < 1e-12) {
        return false;
    }
    roll_deg = std::atan2(ay, az) * kRadToDeg;
    pitch_deg = std::atan2(-ax, std::hypot(ay, az)) * kRadToDeg;
    return std::isfinite(roll_deg) && std::isfinite(pitch_deg);
}

ComplementaryFilter::ComplementaryFilter(double alpha) noexcept {
    set_alpha(alpha);
}

void ComplementaryFilter::reset() noexcept {
    initialized_ = false;
    roll_deg_ = 0.0;
    pitch_deg_ = 0.0;
}

void ComplementaryFilter::set_alpha(double alpha) noexcept {
    if (!std::isfinite(alpha)) {
        alpha_ = 0.98;
    } else if (alpha < 0.0) {
        alpha_ = 0.0;
    } else if (alpha > 1.0) {
        alpha_ = 1.0;
    } else {
        alpha_ = alpha;
    }
}

AttitudeEstimate ComplementaryFilter::update(const double accel_g[3],
                                             const double gyro_dps[3],
                                             double dt_sec) noexcept {
    const double dt = clamp_dt(dt_sec);
    double acc_roll = roll_deg_;
    double acc_pitch = pitch_deg_;
    const bool accel_valid = accel_to_roll_pitch_deg(accel_g, acc_roll, acc_pitch);

    if (!initialized_) {
        if (accel_valid) {
            roll_deg_ = acc_roll;
            pitch_deg_ = acc_pitch;
            initialized_ = true;
        } else {
            roll_deg_ += gyro_dps[0] * dt;
            pitch_deg_ += gyro_dps[1] * dt;
        }
    } else {
        const double pred_roll = roll_deg_ + gyro_dps[0] * dt;
        const double pred_pitch = pitch_deg_ + gyro_dps[1] * dt;
        if (accel_valid) {
            roll_deg_ = alpha_ * pred_roll + (1.0 - alpha_) * acc_roll;
            pitch_deg_ = alpha_ * pred_pitch + (1.0 - alpha_) * acc_pitch;
        } else {
            roll_deg_ = pred_roll;
            pitch_deg_ = pred_pitch;
        }
    }

    AttitudeEstimate est{};
    est.roll_deg = roll_deg_;
    est.pitch_deg = pitch_deg_;
    est.roll_bias_dps = 0.0;
    est.pitch_bias_dps = 0.0;
    est.accel_roll_deg = acc_roll;
    est.accel_pitch_deg = acc_pitch;
    return est;
}

KalmanAxis1D::KalmanAxis1D(double q_angle,
                           double q_bias,
                           double r_measure) noexcept
    : q_angle_(q_angle), q_bias_(q_bias), r_measure_(r_measure) {
    reset();
}

void KalmanAxis1D::reset(double initial_angle_deg,
                         double initial_bias_dps) noexcept {
    angle_deg_ = initial_angle_deg;
    bias_dps_ = initial_bias_dps;
    p00_ = 1.0;
    p01_ = 0.0;
    p10_ = 0.0;
    p11_ = 1.0;
}

void KalmanAxis1D::predict(double gyro_dps, double dt_sec) noexcept {
    const double dt = clamp_dt(dt_sec);
    const double rate = gyro_dps - bias_dps_;
    angle_deg_ += dt * rate;

    p00_ += dt * (dt * p11_ - p01_ - p10_ + q_angle_);
    p01_ -= dt * p11_;
    p10_ -= dt * p11_;
    p11_ += q_bias_ * dt;

    const double sym = 0.5 * (p01_ + p10_);
    p01_ = sym;
    p10_ = sym;
    if (p00_ < 0.0) {
        p00_ = 0.0;
    }
    if (p11_ < 0.0) {
        p11_ = 0.0;
    }
}

void KalmanAxis1D::update_measurement(double measured_angle_deg) noexcept {
    const double s = p00_ + r_measure_;
    if (s <= 1e-12 || !std::isfinite(s)) {
        return;
    }
    const double k0 = p00_ / s;
    const double k1 = p10_ / s;

    const double y = measured_angle_deg - angle_deg_;
    angle_deg_ += k0 * y;
    bias_dps_ += k1 * y;

    const double p00_old = p00_;
    const double p01_old = p01_;

    p00_ -= k0 * p00_old;
    p01_ -= k0 * p01_old;
    p10_ -= k1 * p00_old;
    p11_ -= k1 * p01_old;

    const double sym = 0.5 * (p01_ + p10_);
    p01_ = sym;
    p10_ = sym;
    if (p00_ < 0.0) {
        p00_ = 0.0;
    }
    if (p11_ < 0.0) {
        p11_ = 0.0;
    }
}

double KalmanAxis1D::step(double gyro_dps,
                          double measured_angle_deg,
                          double dt_sec) noexcept {
    predict(gyro_dps, dt_sec);
    update_measurement(measured_angle_deg);
    return angle_deg_;
}

bool KalmanAxis1D::is_positive_definite() const noexcept {
    if (!std::isfinite(p00_) || !std::isfinite(p01_) ||
        !std::isfinite(p10_) || !std::isfinite(p11_)) {
        return false;
    }
    const double det = p00_ * p11_ - p01_ * p10_;
    return p00_ > 0.0 && p11_ > 0.0 && det > 0.0;
}

KalmanAttitudeFilter::KalmanAttitudeFilter(double q_angle,
                                           double q_bias,
                                           double r_measure) noexcept
    : roll_(q_angle, q_bias, r_measure),
      pitch_(q_angle, q_bias, r_measure) {}

void KalmanAttitudeFilter::reset() noexcept {
    roll_.reset();
    pitch_.reset();
    initialized_ = false;
}

AttitudeEstimate KalmanAttitudeFilter::update(const double accel_g[3],
                                              const double gyro_dps[3],
                                              double dt_sec) noexcept {
    const double dt = clamp_dt(dt_sec);
    double acc_roll = roll_.angle();
    double acc_pitch = pitch_.angle();
    const bool accel_valid = accel_to_roll_pitch_deg(accel_g, acc_roll, acc_pitch);

    if (!initialized_) {
        if (accel_valid) {
            roll_.reset(acc_roll, 0.0);
            pitch_.reset(acc_pitch, 0.0);
            initialized_ = true;
        } else {
            roll_.predict(gyro_dps[0], dt);
            pitch_.predict(gyro_dps[1], dt);
        }
    } else {
        roll_.predict(gyro_dps[0], dt);
        pitch_.predict(gyro_dps[1], dt);
        if (accel_valid) {
            roll_.update_measurement(acc_roll);
            pitch_.update_measurement(acc_pitch);
        }
    }

    AttitudeEstimate est{};
    est.roll_deg = roll_.angle();
    est.pitch_deg = pitch_.angle();
    est.roll_bias_dps = roll_.bias();
    est.pitch_bias_dps = pitch_.bias();
    est.accel_roll_deg = acc_roll;
    est.accel_pitch_deg = acc_pitch;
    return est;
}

}  // namespace auto_imu
