// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/json_report.hpp"

#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>

namespace auto_imu {

namespace {

double safe_finite(double v) noexcept {
    return std::isfinite(v) ? v : 0.0;
}

void write_latency_json(std::ostringstream& os,
                        const LatencySummary& lat,
                        int indent) {
    const std::string pad(static_cast<std::size_t>(indent), ' ');
    os << "{\n"
       << pad << "  \"count\": " << lat.count << ",\n"
       << pad << "  \"negative_clamped\": " << lat.negative_clamped << ",\n"
       << pad << "  \"min_us\": " << safe_finite(lat.min_us) << ",\n"
       << pad << "  \"mean_us\": " << safe_finite(lat.mean_us) << ",\n"
       << pad << "  \"p50_us\": " << safe_finite(lat.p50_us) << ",\n"
       << pad << "  \"p95_us\": " << safe_finite(lat.p95_us) << ",\n"
       << pad << "  \"p99_us\": " << safe_finite(lat.p99_us) << ",\n"
       << pad << "  \"p999_us\": " << safe_finite(lat.p999_us) << ",\n"
       << pad << "  \"max_us\": " << safe_finite(lat.max_us) << "\n"
       << pad << "}";
}

}  // namespace

std::string json_escape(const std::string& input) {
    std::string out;
    out.reserve(input.size() + 8U);
    for (char ch : input) {
        const unsigned char c = static_cast<unsigned char>(ch);
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\b':
                out += "\\b";
                break;
            case '\f':
                out += "\\f";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (c < 0x20U) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x",
                                  static_cast<unsigned int>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

std::string format_daemon_report_json(const DaemonReportData& data) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(3);

    const PipelineStats& p = data.pipeline;
    const double rate_measured =
        (data.elapsed_sec > 0.0 && p.samples_processed > 0U)
            ? (static_cast<double>(p.samples_processed) / data.elapsed_sec)
            : 0.0;

    os << "{\n"
       << "  \"device\": \"" << json_escape(data.device_path) << "\",\n"
       << "  \"filter\": \"" << filter_type_to_string(p.filter) << "\",\n"
       << "  \"elapsed_sec\": " << safe_finite(data.elapsed_sec) << ",\n"
       << "  \"measured_rate_hz\": " << safe_finite(rate_measured) << ",\n"
       << "  \"samples_processed\": " << p.samples_processed << ",\n"
       << "  \"batches_read\": " << p.batches_read << ",\n"
       << "  \"batch_size\": " << data.batch_size << ",\n"
       << "  \"first_seq\": " << p.first_seq << ",\n"
       << "  \"last_seq\": " << p.last_seq << ",\n"
       << "  \"first_timestamp_ns\": " << p.first_timestamp_ns << ",\n"
       << "  \"last_timestamp_ns\": " << p.last_timestamp_ns << ",\n"
       << "  \"dt_clamped_count\": " << p.dt_clamped_count << ",\n"
       << "  \"device_removed\": " << (data.device_removed ? "true" : "false") << ",\n"
       << "  \"rt\": {\n"
       << "    \"sched_fifo\": " << (data.rt_enabled ? "true" : "false") << ",\n"
       << "    \"priority\": " << data.rt_priority << ",\n"
       << "    \"mlock\": " << (data.mlock_enabled ? "true" : "false") << ",\n"
       << "    \"cpu_pinned\": " << data.cpu_pinned << "\n"
       << "  },\n"
       << "  \"config\": {\n"
       << "    \"rate_hz\": " << data.config.rate_hz << ",\n"
       << "    \"accel_range_g\": " << accel_range_g(data.config.accel_range_idx) << ",\n"
       << "    \"gyro_range_dps\": " << gyro_range_dps(data.config.gyro_range_idx) << ",\n"
       << "    \"profile\": \"" << profile_to_string(data.config.profile) << "\",\n"
       << "    \"profile_id\": " << data.config.profile << ",\n"
       << "    \"fault_mask\": " << data.config.fault_mask << ",\n"
       << "    \"noise_level\": " << data.config.noise_level << "\n"
       << "  },\n"
       << "  \"attitude\": {\n"
       << "    \"roll_deg\": " << safe_finite(p.last_attitude.roll_deg) << ",\n"
       << "    \"pitch_deg\": " << safe_finite(p.last_attitude.pitch_deg) << ",\n"
       << "    \"roll_bias_dps\": " << safe_finite(p.last_attitude.roll_bias_dps) << ",\n"
       << "    \"pitch_bias_dps\": " << safe_finite(p.last_attitude.pitch_bias_dps) << ",\n"
       << "    \"min_roll_deg\": " << safe_finite(p.min_roll_deg) << ",\n"
       << "    \"max_roll_deg\": " << safe_finite(p.max_roll_deg) << ",\n"
       << "    \"min_pitch_deg\": " << safe_finite(p.min_pitch_deg) << ",\n"
       << "    \"max_pitch_deg\": " << safe_finite(p.max_pitch_deg) << ",\n"
       << "    \"kalman_positive_definite\": "
       << (p.kalman_positive_definite ? "true" : "false") << ",\n"
       << "    \"kalman_cov_trace\": " << safe_finite(p.kalman_cov_trace) << "\n"
       << "  },\n"
       << "  \"faults\": {\n"
       << "    \"saturation_samples\": " << p.faults.saturation_samples << ",\n"
       << "    \"stuck_samples\": " << p.faults.stuck_samples << ",\n"
       << "    \"impact_samples\": " << p.faults.impact_samples << ",\n"
       << "    \"seq_gap_events\": " << p.faults.seq_gap_events << ",\n"
       << "    \"non_monotonic_seq_events\": " << p.faults.non_monotonic_seq_events << ",\n"
       << "    \"total_dropped_seq\": " << p.faults.total_dropped_seq << ",\n"
       << "    \"kernel_flag_clipped_samples\": " << p.faults.kernel_flag_clipped_samples << ",\n"
       << "    \"kernel_flag_sat_samples\": " << p.faults.kernel_flag_sat_samples << ",\n"
       << "    \"kernel_flag_stuck_samples\": " << p.faults.kernel_flag_stuck_samples << ",\n"
       << "    \"kernel_flag_impact_samples\": " << p.faults.kernel_flag_impact_samples << "\n"
       << "  },\n"
       << "  \"client_stats\": {\n"
       << "    \"available\": " << (data.has_client_stats ? "true" : "false") << ",\n"
       << "    \"enqueued\": " << data.client_stats.enqueued << ",\n"
       << "    \"read_samples\": " << data.client_stats.read_samples << ",\n"
       << "    \"overruns\": " << data.client_stats.overruns << ",\n"
       << "    \"fifo_used\": " << data.client_stats.fifo_used << ",\n"
       << "    \"fifo_cap\": " << data.client_stats.fifo_cap << "\n"
       << "  },\n"
       << "  \"latency_us\": ";
    write_latency_json(os, p.latency, 2);
    os << ",\n  \"sample_period_us\": ";
    write_latency_json(os, p.period, 2);
    os << "\n}\n";

    return os.str();
}

}  // namespace auto_imu
