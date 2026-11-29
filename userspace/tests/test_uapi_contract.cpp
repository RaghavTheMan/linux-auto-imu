// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/uapi_contract.hpp"
#include "test_framework.hpp"

namespace {

TEST_CASE(flags_round_trip) {
    const __u32 flags = AUTO_IMU_PACK_FLAGS(
        AUTO_IMU_ACCEL_RANGE_8G,
        AUTO_IMU_GYRO_RANGE_1000DPS,
        AUTO_IMU_PROFILE_CORNERING,
        AUTO_IMU_SFLAG_CLIPPED | AUTO_IMU_SFLAG_FAULT_IMPACT);

    struct auto_imu_sample raw{};
    raw.timestamp_ns = 123456789ULL;
    raw.seq = 42ULL;
    raw.accel[0] = 0;
    raw.accel[1] = 2048;
    raw.accel[2] = -4096;
    raw.gyro[0] = 0;
    raw.gyro[1] = 16384;
    raw.gyro[2] = -16384;
    raw.flags = flags;

    const auto dec = auto_imu::decode_sample(raw);
    CHECK_EQ(dec.timestamp_ns, 123456789ULL);
    CHECK_EQ(dec.seq, 42ULL);
    CHECK_EQ(dec.accel_range_idx, static_cast<uint32_t>(AUTO_IMU_ACCEL_RANGE_8G));
    CHECK_EQ(dec.gyro_range_idx, static_cast<uint32_t>(AUTO_IMU_GYRO_RANGE_1000DPS));
    CHECK_EQ(dec.profile, static_cast<uint32_t>(AUTO_IMU_PROFILE_CORNERING));
    CHECK(dec.clipped);
    CHECK(!dec.fault_sat);
    CHECK(!dec.fault_stuck);
    CHECK(dec.fault_impact);

    // At 8G: 16384 >> 2 = 4096 LSB/g
    CHECK_NEAR(dec.accel_g[0], 0.0, 1e-9);
    CHECK_NEAR(dec.accel_g[1], 0.5, 1e-9);
    CHECK_NEAR(dec.accel_g[2], -1.0, 1e-9);

    // At 1000 dps: 16384 / 32768 * 1000 = 500 dps
    CHECK_NEAR(dec.gyro_dps[0], 0.0, 1e-9);
    CHECK_NEAR(dec.gyro_dps[1], 500.0, 1e-9);
    CHECK_NEAR(dec.gyro_dps[2], -500.0, 1e-9);
}

TEST_CASE(all_ranges_scaling) {
    const uint32_t expected_g[4] = {2U, 4U, 8U, 16U};
    const uint32_t expected_dps[4] = {250U, 500U, 1000U, 2000U};
    for (uint32_t idx = 0; idx < 4U; ++idx) {
        CHECK_EQ(auto_imu::accel_range_g(idx), expected_g[idx]);
        CHECK_EQ(auto_imu::gyro_range_dps(idx), expected_dps[idx]);

        struct auto_imu_sample raw{};
        raw.accel[2] = static_cast<int16_t>(16384U >> idx);  // exactly +1.0 g
        raw.gyro[0] = 16384;                                 // exactly +0.5 * FS
        raw.flags = AUTO_IMU_PACK_FLAGS(idx, idx, AUTO_IMU_PROFILE_IDLE, 0U);
        const auto dec = auto_imu::decode_sample(raw);
        CHECK_NEAR(dec.accel_g[2], 1.0, 1e-9);
        CHECK_NEAR(dec.gyro_dps[0], 0.5 * static_cast<double>(expected_dps[idx]), 1e-9);
    }
}

TEST_CASE(cli_parsers) {
    uint32_t out = 0;
    CHECK(auto_imu::parse_profile("hard_brake", out));
    CHECK_EQ(out, static_cast<uint32_t>(AUTO_IMU_PROFILE_HARD_BRAKE));
    CHECK(auto_imu::parse_profile("2", out));
    CHECK_EQ(out, static_cast<uint32_t>(AUTO_IMU_PROFILE_CORNERING));
    CHECK(!auto_imu::parse_profile("nonexistent", out));
    CHECK(!auto_imu::parse_profile("99", out));

    CHECK(auto_imu::parse_accel_range_g("16", out));
    CHECK_EQ(out, static_cast<uint32_t>(AUTO_IMU_ACCEL_RANGE_16G));
    CHECK(auto_imu::parse_accel_range_g("4g", out));
    CHECK_EQ(out, static_cast<uint32_t>(AUTO_IMU_ACCEL_RANGE_4G));
    CHECK(!auto_imu::parse_accel_range_g("32", out));

    CHECK(auto_imu::parse_gyro_range_dps("2000", out));
    CHECK_EQ(out, static_cast<uint32_t>(AUTO_IMU_GYRO_RANGE_2000DPS));
    CHECK(!auto_imu::parse_gyro_range_dps("123", out));

    CHECK(auto_imu::parse_fault_mask("saturation,high_g", out));
    CHECK_EQ(out, static_cast<uint32_t>(AUTO_IMU_FAULT_SATURATION | AUTO_IMU_FAULT_HIGH_G));
    CHECK(auto_imu::parse_fault_mask("none", out));
    CHECK_EQ(out, static_cast<uint32_t>(AUTO_IMU_FAULT_NONE));
    CHECK(!auto_imu::parse_fault_mask("0x80", out));
    CHECK(!auto_imu::parse_fault_mask("unknown_fault", out));
}

}  // namespace

int main() {
    return auto_imu_test::run_all("test_uapi_contract");
}
