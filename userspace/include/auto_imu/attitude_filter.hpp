// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cstdint>

namespace auto_imu {

inline constexpr double kMinDtSec = 1e-4;
inline constexpr double kMaxDtSec = 0.1;
inline constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

double clamp_dt(double dt_sec, bool* was_clamped = nullptr) noexcept;

double compute_clamped_dt(uint64_t prev_ts_ns,
                          uint64_t cur_ts_ns,
                          double nominal_dt_sec,
                          bool* was_clamped = nullptr) noexcept;

bool accel_to_roll_pitch_deg(const double accel_g[3],
                             double& roll_deg,
                             double& pitch_deg) noexcept;

struct AttitudeEstimate {
    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    double roll_bias_dps = 0.0;
    double pitch_bias_dps = 0.0;
    double accel_roll_deg = 0.0;
    double accel_pitch_deg = 0.0;
};

class ComplementaryFilter {
   public:
    explicit ComplementaryFilter(double alpha = 0.98) noexcept;

    void reset() noexcept;
    void set_alpha(double alpha) noexcept;
    double alpha() const noexcept { return alpha_; }
    bool initialized() const noexcept { return initialized_; }

    AttitudeEstimate update(const double accel_g[3],
                            const double gyro_dps[3],
                            double dt_sec) noexcept;

   private:
    double alpha_ = 0.98;
    bool initialized_ = false;
    double roll_deg_ = 0.0;
    double pitch_deg_ = 0.0;
};

class KalmanAxis1D {
   public:
    KalmanAxis1D(double q_angle = 0.001,
                 double q_bias = 0.003,
                 double r_measure = 0.03) noexcept;

    void reset(double initial_angle_deg = 0.0,
               double initial_bias_dps = 0.0) noexcept;

    void predict(double gyro_dps, double dt_sec) noexcept;
    void update_measurement(double measured_angle_deg) noexcept;
    double step(double gyro_dps,
                double measured_angle_deg,
                double dt_sec) noexcept;

    double angle() const noexcept { return angle_deg_; }
    double bias() const noexcept { return bias_dps_; }
    double covariance_trace() const noexcept { return p00_ + p11_; }
    bool is_positive_definite() const noexcept;

   private:
    double q_angle_;
    double q_bias_;
    double r_measure_;
    double angle_deg_ = 0.0;
    double bias_dps_ = 0.0;
    double p00_ = 1.0;
    double p01_ = 0.0;
    double p10_ = 0.0;
    double p11_ = 1.0;
};

class KalmanAttitudeFilter {
   public:
    KalmanAttitudeFilter(double q_angle = 0.001,
                         double q_bias = 0.003,
                         double r_measure = 0.03) noexcept;

    void reset() noexcept;
    bool initialized() const noexcept { return initialized_; }

    AttitudeEstimate update(const double accel_g[3],
                            const double gyro_dps[3],
                            double dt_sec) noexcept;

    const KalmanAxis1D& roll_axis() const noexcept { return roll_; }
    const KalmanAxis1D& pitch_axis() const noexcept { return pitch_; }

   private:
    KalmanAxis1D roll_;
    KalmanAxis1D pitch_;
    bool initialized_ = false;
};

}  // namespace auto_imu
