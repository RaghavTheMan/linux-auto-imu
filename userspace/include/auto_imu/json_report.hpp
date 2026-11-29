// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cstdint>
#include <string>

#include "auto_imu.h"
#include "auto_imu/fusion_pipeline.hpp"

namespace auto_imu {

struct DaemonReportData {
    std::string device_path;
    struct auto_imu_config config{};
    struct auto_imu_client_stats client_stats{};
    bool has_client_stats = false;
    bool device_removed = false;
    bool rt_enabled = false;
    int rt_priority = 0;
    bool mlock_enabled = false;
    int cpu_pinned = -1;
    std::size_t batch_size = 64;
    double elapsed_sec = 0.0;
    PipelineStats pipeline{};
};

std::string json_escape(const std::string& input);
std::string format_daemon_report_json(const DaemonReportData& data);

}  // namespace auto_imu
