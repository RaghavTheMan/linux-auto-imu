// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/attitude_filter.hpp"
#include "test_framework.hpp"

#include <cmath>

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

void make_static_accel(double roll_deg, double pitch_deg, double out_g[3]) {
    const double r = roll_deg * kDegToRad;
    const double p = pitch_deg * kDegToRad;
    // Gravity vector in body frame matching accel_to_roll_pitch_deg:
    // roll = atan2(ay, az), pitch = atan2(-ax, hypot(ay, az))
    out_g[0] = -std::sin(p);
    out_g[1] = std::cos(p) * std::sin(r);
    out_g[2] = std::cos(p) * std::cos(r);
}

TEST_CASE(complementary_static_tilt) {
    auto_imu::ComplementaryFilter cf(0.98);
    double accel[3]{};
    make_static_accel(20.0, -15.0, accel);
    const double gyro[3] = {0.0, 0.0, 0.0};

    auto_imu::AttitudeEstimate est{};
    for (int i = 0; i < 200; ++i) {
        est = cf.update(accel, gyro, 0.005);
    }
    CHECK_NEAR(est.roll_deg, 20.0, 0.1);
    CHECK_NEAR(est.pitch_deg, -15.0, 0.1);
}

TEST_CASE(kalman_converges_on_injected_gyro_bias) {
    auto_imu::KalmanAttitudeFilter kf;
    double accel[3]{};
    make_static_accel(15.0, -10.0, accel);

    // True angular rate is 0 deg/s, but gyro injects constant bias:
    // roll_bias = +12.0 deg/s, pitch_bias = -8.5 deg/s
    const double gyro[3] = {12.0, -8.5, 0.0};
    const double dt = 0.005;  // 200 Hz

    auto_imu::AttitudeEstimate est{};
    for (int i = 0; i < 3000; ++i) {
        est = kf.update(accel, gyro, dt);
    }

    CHECK_NEAR(est.roll_deg, 15.0, 0.5);
    CHECK_NEAR(est.pitch_deg, -10.0, 0.5);
    CHECK_NEAR(est.roll_bias_dps, 12.0, 0.25);
    CHECK_NEAR(est.pitch_bias_dps, -8.5, 0.25);
    CHECK(kf.roll_axis().is_positive_definite());
    CHECK(kf.pitch_axis().is_positive_definite());
}

TEST_CASE(dt_clamping_protects_kalman_covariance) {
    bool clamped = false;
    // First sample: uses nominal dt without flagging clamp
    CHECK_NEAR(auto_imu::compute_clamped_dt(0ULL, 1000000000ULL, 0.005, &clamped),
               0.005, 1e-9);
    CHECK(!clamped);

    // Huge 10-second gap -> clamped to kMaxDtSec (0.1s)
    CHECK_NEAR(auto_imu::compute_clamped_dt(1000000000ULL, 11000000000ULL, 0.005, &clamped),
               auto_imu::kMaxDtSec, 1e-9);
    CHECK(clamped);

    // Non-increasing timestamp -> fallback to nominal dt + clamped
    CHECK_NEAR(auto_imu::compute_clamped_dt(2000ULL, 1000ULL, 0.005, &clamped),
               0.005, 1e-9);
    CHECK(clamped);

    // Tiny 1-ns delta -> clamped to kMinDtSec (1e-4s)
    CHECK_NEAR(auto_imu::compute_clamped_dt(1000ULL, 1001ULL, 0.005, &clamped),
               auto_imu::kMinDtSec, 1e-9);
    CHECK(clamped);

    // Feed 50 huge 10-second jumps into KalmanAttitudeFilter via compute_clamped_dt
    auto_imu::KalmanAttitudeFilter kf;
    double accel[3]{};
    make_static_accel(5.0, -5.0, accel);
    const double gyro[3] = {1.0, -1.0, 0.0};

    uint64_t ts = 1000000000ULL;
    uint64_t prev_ts = 0ULL;
    for (int i = 0; i < 50; ++i) {
        const double dt = auto_imu::compute_clamped_dt(prev_ts, ts, 0.005, &clamped);
        const auto est = kf.update(accel, gyro, dt);
        CHECK(std::isfinite(est.roll_deg));
        CHECK(std::isfinite(est.pitch_deg));
        CHECK(kf.roll_axis().is_positive_definite());
        CHECK(kf.pitch_axis().is_positive_definite());
        prev_ts = ts;
        ts += 10000000000ULL;  // +10s jump each iteration
    }
}

TEST_CASE(degenerate_zero_accel_guard) {
    auto_imu::KalmanAttitudeFilter kf;
    double valid_accel[3] = {0.0, 0.0, 1.0};
    const double gyro[3] = {0.0, 0.0, 0.0};
    (void)kf.update(valid_accel, gyro, 0.005);

    const double zero_accel[3] = {0.0, 0.0, 0.0};
    const auto est = kf.update(zero_accel, gyro, 0.005);
    CHECK(std::isfinite(est.roll_deg));
    CHECK(std::isfinite(est.pitch_deg));
    CHECK(kf.roll_axis().is_positive_definite());
    CHECK(kf.pitch_axis().is_positive_definite());
}

}  // namespace

int main() {
    return auto_imu_test::run_all("test_attitude_filter");
}
