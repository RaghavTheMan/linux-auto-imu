// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/fault_detector.hpp"
#include "test_framework.hpp"

namespace {

struct auto_imu_sample make_sample(uint64_t seq,
                                   uint64_t ts_ns,
                                   int16_t ax,
                                   int16_t ay,
                                   int16_t az,
                                   int16_t gx,
                                   int16_t gy,
                                   int16_t gz,
                                   uint32_t sflags = 0U,
                                   uint32_t accel_range = AUTO_IMU_ACCEL_RANGE_4G) {
    struct auto_imu_sample s{};
    s.seq = seq;
    s.timestamp_ns = ts_ns;
    s.accel[0] = ax;
    s.accel[1] = ay;
    s.accel[2] = az;
    s.gyro[0] = gx;
    s.gyro[1] = gy;
    s.gyro[2] = gz;
    s.flags = AUTO_IMU_PACK_FLAGS(accel_range, AUTO_IMU_GYRO_RANGE_500DPS,
                                  AUTO_IMU_PROFILE_IDLE, sflags);
    return s;
}

TEST_CASE(clean_stream_no_faults) {
    auto_imu::FaultDetector det;
    for (uint64_t i = 1; i <= 20; ++i) {
        const auto raw = make_sample(i, i * 5000000ULL,
                                     static_cast<int16_t>(i * 10), 0, 4096,
                                     0, 0, 0);
        const auto dec = auto_imu::decode_sample(raw);
        const uint32_t f = det.process(raw, dec);
        CHECK_EQ(f, auto_imu::FaultBits::kNone);
    }
    const auto& sum = det.summary();
    CHECK_EQ(sum.saturation_samples, 0ULL);
    CHECK_EQ(sum.stuck_samples, 0ULL);
    CHECK_EQ(sum.impact_samples, 0ULL);
    CHECK_EQ(sum.seq_gap_events, 0ULL);
}

TEST_CASE(saturation_and_impact_detection) {
    auto_imu::FaultDetector det;

    // Saturation rail (+32767) at 16G -> also high-G (> 6g)
    auto raw = make_sample(1, 5000000ULL,
                           AUTO_IMU_ADC_MAX, 0, 0, 0, 0, 0,
                           AUTO_IMU_SFLAG_FAULT_SAT | AUTO_IMU_SFLAG_CLIPPED,
                           AUTO_IMU_ACCEL_RANGE_16G);
    auto dec = auto_imu::decode_sample(raw);
    uint32_t f = det.process(raw, dec);
    CHECK((f & auto_imu::FaultBits::kSaturation) != 0U);
    CHECK((f & auto_imu::FaultBits::kHighGImpact) != 0U);
    CHECK_EQ(det.summary().kernel_flag_sat_samples, 1ULL);
    CHECK_EQ(det.summary().kernel_flag_clipped_samples, 1ULL);

    // Pure high-G without rail saturation: at 16G (2048 LSB/g), 16384 = 8.0 g >= 6.0 g
    raw = make_sample(2, 10000000ULL,
                      16384, 0, 2048, 0, 0, 0,
                      AUTO_IMU_SFLAG_FAULT_IMPACT,
                      AUTO_IMU_ACCEL_RANGE_16G);
    dec = auto_imu::decode_sample(raw);
    f = det.process(raw, dec);
    CHECK((f & auto_imu::FaultBits::kSaturation) == 0U);
    CHECK((f & auto_imu::FaultBits::kHighGImpact) != 0U);
    CHECK_EQ(det.summary().impact_samples, 2ULL);
    CHECK_EQ(det.summary().kernel_flag_impact_samples, 1ULL);
}

TEST_CASE(stuck_sensor_threshold_and_recovery) {
    auto_imu::FaultDetectorConfig cfg;
    cfg.stuck_threshold_samples = 4U;
    auto_imu::FaultDetector det(cfg);

    for (uint64_t i = 1; i <= 3; ++i) {
        const auto raw = make_sample(i, i * 5000000ULL, 10, 20, 4096, 1, 2, 3);
        const uint32_t f = det.process(raw, auto_imu::decode_sample(raw));
        CHECK((f & auto_imu::FaultBits::kStuckSensor) == 0U);
    }

    // 4th identical sample triggers stuck-sensor fault
    {
        const auto raw = make_sample(4, 20000000ULL, 10, 20, 4096, 1, 2, 3);
        const uint32_t f = det.process(raw, auto_imu::decode_sample(raw));
        CHECK((f & auto_imu::FaultBits::kStuckSensor) != 0U);
    }

    // Changing one channel clears stuck state
    {
        const auto raw = make_sample(5, 25000000ULL, 11, 20, 4096, 1, 2, 3);
        const uint32_t f = det.process(raw, auto_imu::decode_sample(raw));
        CHECK((f & auto_imu::FaultBits::kStuckSensor) == 0U);
    }
    CHECK_EQ(det.summary().stuck_samples, 1ULL);
}

TEST_CASE(sequence_gap_and_non_monotonic) {
    auto_imu::FaultDetector det;
    auto r1 = make_sample(10, 10000000ULL, 1, 0, 4096, 0, 0, 0);
    CHECK_EQ(det.process(r1, auto_imu::decode_sample(r1)), auto_imu::FaultBits::kNone);

    // Jump 10 -> 15 (4 dropped samples: 11, 12, 13, 14)
    auto r2 = make_sample(15, 35000000ULL, 2, 0, 4096, 0, 0, 0);
    CHECK_EQ(det.process(r2, auto_imu::decode_sample(r2)), auto_imu::FaultBits::kSeqGap);
    CHECK_EQ(det.summary().seq_gap_events, 1ULL);
    CHECK_EQ(det.summary().total_dropped_seq, 4ULL);
    CHECK_EQ(det.summary().non_monotonic_seq_events, 0ULL);

    // Duplicate/non-monotonic seq 15 -> 15
    auto r3 = make_sample(15, 40000000ULL, 3, 0, 4096, 0, 0, 0);
    CHECK_EQ(det.process(r3, auto_imu::decode_sample(r3)), auto_imu::FaultBits::kSeqGap);
    CHECK_EQ(det.summary().seq_gap_events, 2ULL);
    CHECK_EQ(det.summary().non_monotonic_seq_events, 1ULL);
}

}  // namespace

int main() {
    return auto_imu_test::run_all("test_fault_detector");
}
