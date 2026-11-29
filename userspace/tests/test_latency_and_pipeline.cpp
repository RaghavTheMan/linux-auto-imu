// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/fusion_pipeline.hpp"
#include "auto_imu/json_report.hpp"
#include "auto_imu/latency_tracker.hpp"
#include "test_framework.hpp"

#include <vector>

namespace {

TEST_CASE(latency_tracker_bands_and_percentiles) {
    auto_imu::LatencyTracker lt;

    // Negative delta clamped to 0
    lt.record_delta(1000ULL, 2000ULL);
    CHECK_EQ(lt.negative_clamped(), 1ULL);

    // Populate across all bands
    lt.record_ns(50000ULL);        // 50 us (band 0)
    lt.record_ns(2500000ULL);      // 2,500 us (band 1)
    lt.record_ns(35000000ULL);     // 35,000 us (band 2)
    lt.record_ns(250000000ULL);    // 250,000 us (band 3)
    lt.record_ns(1500000000ULL);   // 1,500,000 us (band 4 overflow)

    const auto s = lt.summarize();
    CHECK_EQ(s.count, 6ULL);
    CHECK_EQ(s.negative_clamped, 1ULL);
    CHECK_NEAR(s.min_us, 0.0, 1e-6);
    CHECK_NEAR(s.max_us, 1500000.0, 1e-3);
    CHECK(s.min_us <= s.p50_us);
    CHECK(s.p50_us <= s.p95_us);
    CHECK(s.p95_us <= s.p99_us);
    CHECK(s.p99_us <= s.p999_us);
    CHECK(s.p999_us <= s.max_us);
}

TEST_CASE(fusion_pipeline_and_json_report) {
    auto_imu::PipelineConfig cfg;
    cfg.filter = auto_imu::FilterType::kKalman;
    cfg.nominal_rate_hz = 200.0;
    auto_imu::FusionPipeline pipeline(cfg);

    std::vector<struct auto_imu_sample> batch(10);
    uint64_t ts = 1000000000ULL;
    for (std::size_t i = 0; i < batch.size(); ++i) {
        if (i == 5U) {
            ts += 500000000ULL;  // 500 ms jump -> clamped to 0.1s
        } else if (i > 0U) {
            ts += 5000000ULL;
        }
        batch[i].timestamp_ns = ts;
        batch[i].seq = static_cast<uint64_t>(i + 1U);
        batch[i].accel[0] = 0;
        batch[i].accel[1] = 0;
        batch[i].accel[2] = 4096;  // 1g @ 4G
        batch[i].gyro[0] = 0;
        batch[i].gyro[1] = 0;
        batch[i].gyro[2] = 0;
        batch[i].flags = AUTO_IMU_PACK_FLAGS(AUTO_IMU_ACCEL_RANGE_4G,
                                             AUTO_IMU_GYRO_RANGE_500DPS,
                                             AUTO_IMU_PROFILE_IDLE, 0U);
    }

    pipeline.process_batch(batch.data(), batch.size(), ts + 100000ULL);
    const auto snap = pipeline.snapshot();
    CHECK_EQ(snap.samples_processed, 10ULL);
    CHECK_EQ(snap.batches_read, 1ULL);
    CHECK_EQ(snap.dt_clamped_count, 1ULL);
    CHECK(snap.kalman_positive_definite);

    auto_imu::DaemonReportData rep;
    rep.device_path = "/dev/auto_imu\"test";
    rep.config.rate_hz = 200U;
    rep.config.accel_range_idx = AUTO_IMU_ACCEL_RANGE_4G;
    rep.config.gyro_range_idx = AUTO_IMU_GYRO_RANGE_500DPS;
    rep.config.profile = AUTO_IMU_PROFILE_IDLE;
    rep.has_client_stats = true;
    rep.client_stats.fifo_cap = AUTO_IMU_CLIENT_FIFO_CAP;
    rep.elapsed_sec = 0.5;
    rep.pipeline = snap;

    const std::string json = auto_imu::format_daemon_report_json(rep);
    CHECK(json.find("\"filter\": \"kalman\"") != std::string::npos);
    CHECK(json.find("\"samples_processed\": 10") != std::string::npos);
    CHECK(json.find("\"dt_clamped_count\": 1") != std::string::npos);
    CHECK(json.find("\\\"test") != std::string::npos);
    CHECK(json.find("nan") == std::string::npos);
    CHECK(json.find("inf") == std::string::npos);
}

}  // namespace

int main() {
    return auto_imu_test::run_all("test_latency_and_pipeline");
}
