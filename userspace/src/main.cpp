// SPDX-License-Identifier: GPL-2.0
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "auto_imu/fusion_pipeline.hpp"
#include "auto_imu/imu_device.hpp"
#include "auto_imu/json_report.hpp"
#include "auto_imu/rt_utils.hpp"
#include "auto_imu/uapi_contract.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void handle_signal(int /*sig*/) {
    g_stop = 1;
}

struct DaemonOptions {
    std::string device = AUTO_IMU_DEFAULT_DEV_PATH;
    auto_imu::FilterType filter = auto_imu::FilterType::kKalman;
    double alpha = 0.98;
    bool has_rate = false;
    uint32_t rate_hz = AUTO_IMU_DEFAULT_RATE_HZ;
    bool has_profile = false;
    uint32_t profile = AUTO_IMU_PROFILE_IDLE;
    bool has_accel_range = false;
    uint32_t accel_range_idx = AUTO_IMU_ACCEL_RANGE_4G;
    bool has_gyro_range = false;
    uint32_t gyro_range_idx = AUTO_IMU_GYRO_RANGE_500DPS;
    bool has_noise = false;
    uint32_t noise_level = 5;
    bool has_fault = false;
    uint32_t fault_mask = AUTO_IMU_FAULT_NONE;
    double duration_sec = 0.0;
    uint64_t max_samples = 0;
    std::size_t batch_size = 64U;
    int rt_prio = 0;
    bool mlock = false;
    int cpu = -1;
    bool no_flush = false;
    std::string json_out;
    bool quiet = false;
    bool show_help = false;
};

void print_usage(const char* argv0) {
    std::cout
        << "Usage: " << argv0 << " [OPTIONS]\n"
        << "Options:\n"
        << "  --device=PATH         Character device path (default: "
        << AUTO_IMU_DEFAULT_DEV_PATH << ")\n"
        << "  --filter=MODE         kalman | complementary (default: kalman)\n"
        << "  --alpha=FLOAT         Complementary filter alpha [0..1] (default: 0.98)\n"
        << "  --rate=HZ             Sampling rate [50..1000] Hz\n"
        << "  --profile=NAME        idle | const_accel | cornering | vibration | hard_brake\n"
        << "  --accel-range=G       2 | 4 | 8 | 16\n"
        << "  --gyro-range=DPS      250 | 500 | 1000 | 2000\n"
        << "  --noise=N             Synthetic noise level [0..100]\n"
        << "  --fault=MASK          none | saturation | stuck | high_g | comma-list | hex\n"
        << "  --duration=SEC        Stream duration in seconds (0 = until signal)\n"
        << "  --max-samples=N       Stop after N samples (0 = unlimited)\n"
        << "  --batch-size=N        Pre-allocated read batch size [1..512] (default: 64)\n"
        << "  --rt-prio=N           Enable SCHED_FIFO at priority [1..99] (0 = off)\n"
        << "  --mlock               Lock memory via mlockall + pre-fault stack\n"
        << "  --cpu=N               Pin daemon to CPU core N\n"
        << "  --no-flush            Do not flush client FIFO before streaming\n"
        << "  --json-out=PATH       Write JSON telemetry to PATH ('-' for stdout)\n"
        << "  --quiet               Suppress human-readable stdout summary\n"
        << "  -h, --help            Show this help message\n";
}

bool starts_with(const std::string& s, const char* prefix, std::string& val_out) {
    const std::size_t plen = std::strlen(prefix);
    if (s.compare(0, plen, prefix) == 0) {
        val_out = s.substr(plen);
        return true;
    }
    return false;
}

bool parse_u32(const std::string& s, uint32_t& out) {
    if (s.empty()) {
        return false;
    }
    char* end = nullptr;
    const unsigned long v = std::strtoul(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0' || v > 0xFFFFFFFFUL) {
        return false;
    }
    out = static_cast<uint32_t>(v);
    return true;
}

bool parse_u64(const std::string& s, uint64_t& out) {
    if (s.empty()) {
        return false;
    }
    char* end = nullptr;
    const unsigned long long v = std::strtoull(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') {
        return false;
    }
    out = static_cast<uint64_t>(v);
    return true;
}

bool parse_double(const std::string& s, double& out) {
    if (s.empty()) {
        return false;
    }
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0') {
        return false;
    }
    out = v;
    return true;
}

bool parse_args(int argc, char** argv, DaemonOptions& opts, std::string& err) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        std::string val;

        if (arg == "-h" || arg == "--help") {
            opts.show_help = true;
            return true;
        }
        if (arg == "--mlock") {
            opts.mlock = true;
            continue;
        }
        if (arg == "--no-flush") {
            opts.no_flush = true;
            continue;
        }
        if (arg == "--quiet") {
            opts.quiet = true;
            continue;
        }
        if (starts_with(arg, "--device=", val)) {
            opts.device = val;
        } else if (starts_with(arg, "--filter=", val)) {
            if (val == "kalman") {
                opts.filter = auto_imu::FilterType::kKalman;
            } else if (val == "complementary") {
                opts.filter = auto_imu::FilterType::kComplementary;
            } else {
                err = "Invalid --filter value: " + val;
                return false;
            }
        } else if (starts_with(arg, "--alpha=", val)) {
            if (!parse_double(val, opts.alpha) || opts.alpha < 0.0 || opts.alpha > 1.0) {
                err = "Invalid --alpha value: " + val;
                return false;
            }
        } else if (starts_with(arg, "--rate=", val)) {
            if (!parse_u32(val, opts.rate_hz) ||
                opts.rate_hz < AUTO_IMU_MIN_RATE_HZ ||
                opts.rate_hz > AUTO_IMU_MAX_RATE_HZ) {
                err = "Invalid --rate value (expected 50..1000): " + val;
                return false;
            }
            opts.has_rate = true;
        } else if (starts_with(arg, "--profile=", val)) {
            if (!auto_imu::parse_profile(val, opts.profile)) {
                err = "Invalid --profile value: " + val;
                return false;
            }
            opts.has_profile = true;
        } else if (starts_with(arg, "--accel-range=", val)) {
            if (!auto_imu::parse_accel_range_g(val, opts.accel_range_idx)) {
                err = "Invalid --accel-range value: " + val;
                return false;
            }
            opts.has_accel_range = true;
        } else if (starts_with(arg, "--gyro-range=", val)) {
            if (!auto_imu::parse_gyro_range_dps(val, opts.gyro_range_idx)) {
                err = "Invalid --gyro-range value: " + val;
                return false;
            }
            opts.has_gyro_range = true;
        } else if (starts_with(arg, "--noise=", val)) {
            if (!parse_u32(val, opts.noise_level) ||
                opts.noise_level > AUTO_IMU_MAX_NOISE_LEVEL) {
                err = "Invalid --noise value (expected 0..100): " + val;
                return false;
            }
            opts.has_noise = true;
        } else if (starts_with(arg, "--fault=", val)) {
            if (!auto_imu::parse_fault_mask(val, opts.fault_mask)) {
                err = "Invalid --fault value: " + val;
                return false;
            }
            opts.has_fault = true;
        } else if (starts_with(arg, "--duration=", val)) {
            if (!parse_double(val, opts.duration_sec) || opts.duration_sec < 0.0) {
                err = "Invalid --duration value: " + val;
                return false;
            }
        } else if (starts_with(arg, "--max-samples=", val)) {
            if (!parse_u64(val, opts.max_samples)) {
                err = "Invalid --max-samples value: " + val;
                return false;
            }
        } else if (starts_with(arg, "--batch-size=", val)) {
            uint32_t bs = 0;
            if (!parse_u32(val, bs) || bs < 1U || bs > AUTO_IMU_CLIENT_FIFO_CAP) {
                err = "Invalid --batch-size value (expected 1..512): " + val;
                return false;
            }
            opts.batch_size = static_cast<std::size_t>(bs);
        } else if (starts_with(arg, "--rt-prio=", val)) {
            uint32_t prio = 0;
            if (!parse_u32(val, prio) || prio > 99U) {
                err = "Invalid --rt-prio value (expected 0..99): " + val;
                return false;
            }
            opts.rt_prio = static_cast<int>(prio);
        } else if (starts_with(arg, "--cpu=", val)) {
            uint32_t cpu = 0;
            if (!parse_u32(val, cpu) || cpu >= 1024U) {
                err = "Invalid --cpu value: " + val;
                return false;
            }
            opts.cpu = static_cast<int>(cpu);
        } else if (starts_with(arg, "--json-out=", val)) {
            opts.json_out = val;
        } else {
            err = "Unknown option: " + arg;
            return false;
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    DaemonOptions opts;
    std::string arg_err;
    if (!parse_args(argc, argv, opts, arg_err)) {
        std::cerr << "ERROR: " << arg_err << "\n";
        print_usage(argv[0]);
        return 2;
    }
    if (opts.show_help) {
        print_usage(argv[0]);
        return 0;
    }

    auto_imu::ImuDevice dev;
    int sys_err = 0;
    if (!dev.open(opts.device, true, &sys_err)) {
        std::cerr << "ERROR: Failed to open " << opts.device << ": "
                  << std::strerror(sys_err) << " (errno=" << sys_err << ")\n";
        return 1;
    }

    struct auto_imu_config cfg{};
    if (!dev.get_config(cfg, &sys_err)) {
        std::cerr << "ERROR: GET_CONFIG failed: " << std::strerror(sys_err) << "\n";
        return 1;
    }

    bool cfg_changed = false;
    if (opts.has_rate && cfg.rate_hz != opts.rate_hz) {
        cfg.rate_hz = opts.rate_hz;
        cfg_changed = true;
    }
    if (opts.has_profile && cfg.profile != opts.profile) {
        cfg.profile = opts.profile;
        cfg_changed = true;
    }
    if (opts.has_accel_range && cfg.accel_range_idx != opts.accel_range_idx) {
        cfg.accel_range_idx = opts.accel_range_idx;
        cfg_changed = true;
    }
    if (opts.has_gyro_range && cfg.gyro_range_idx != opts.gyro_range_idx) {
        cfg.gyro_range_idx = opts.gyro_range_idx;
        cfg_changed = true;
    }
    if (opts.has_noise && cfg.noise_level != opts.noise_level) {
        cfg.noise_level = opts.noise_level;
        cfg_changed = true;
    }
    if (opts.has_fault && cfg.fault_mask != opts.fault_mask) {
        cfg.fault_mask = opts.fault_mask;
        cfg_changed = true;
    }
    cfg.reserved[0] = 0U;
    cfg.reserved[1] = 0U;

    if (cfg_changed) {
        if (!dev.set_config(cfg, &sys_err)) {
            std::cerr << "ERROR: SET_CONFIG failed: " << std::strerror(sys_err) << "\n";
            return 1;
        }
        if (!dev.get_config(cfg, &sys_err)) {
            std::cerr << "ERROR: GET_CONFIG after SET_CONFIG failed: "
                      << std::strerror(sys_err) << "\n";
            return 1;
        }
    }

    // Pre-allocate all hot-loop storage before entering epoll_wait.
    std::vector<struct auto_imu_sample> batch_buf(opts.batch_size);

    auto_imu::PipelineConfig pipe_cfg;
    pipe_cfg.filter = opts.filter;
    pipe_cfg.complementary_alpha = opts.alpha;
    pipe_cfg.nominal_rate_hz = static_cast<double>(cfg.rate_hz);
    auto_imu::FusionPipeline pipeline(pipe_cfg);

    struct sigaction sa{};
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    ::sigaction(SIGINT, &sa, nullptr);
    ::sigaction(SIGTERM, &sa, nullptr);

    if (!opts.no_flush) {
        (void)dev.flush(&sys_err);
    }

    if (opts.cpu >= 0) {
        std::string rt_err;
        if (!auto_imu::pin_to_cpu(opts.cpu, &rt_err)) {
            std::cerr << "ERROR: " << rt_err << "\n";
            return 1;
        }
    }

    bool rt_enabled = false;
    if (opts.rt_prio > 0) {
        std::string rt_err;
        if (!auto_imu::apply_rt_priority(opts.rt_prio, &rt_err)) {
            std::cerr << "ERROR: " << rt_err << "\n";
            return 1;
        }
        rt_enabled = true;
    }

    bool mlock_enabled = false;
    if (opts.mlock) {
        std::string rt_err;
        if (!auto_imu::lock_memory(&rt_err)) {
            std::cerr << "ERROR: " << rt_err << "\n";
            return 1;
        }
        auto_imu::pre_fault_stack();
        mlock_enabled = true;
    }

    const uint64_t start_ns = auto_imu::now_monotonic_ns();
    const uint64_t deadline_ns =
        (opts.duration_sec > 0.0)
            ? (start_ns + static_cast<uint64_t>(opts.duration_sec * 1e9))
            : 0ULL;

    bool device_removed = false;
    int loop_err = 0;
    uint64_t total_read = 0ULL;

    // Hot path: strictly zero heap allocations, zero logging, zero JSON formatting.
    while (!g_stop) {
        int timeout_ms = 100;
        if (deadline_ns > 0ULL) {
            const uint64_t now = auto_imu::now_monotonic_ns();
            if (now >= deadline_ns) {
                break;
            }
            const uint64_t rem_ms = (deadline_ns - now) / 1000000ULL;
            timeout_ms = static_cast<int>(std::min<uint64_t>(100ULL, std::max<uint64_t>(1ULL, rem_ms)));
        }

        uint32_t events = 0U;
        const auto ws = dev.wait_readable(timeout_ms, &events, &sys_err);
        if (ws == auto_imu::WaitStatus::kTimeout ||
            ws == auto_imu::WaitStatus::kInterrupted) {
            continue;
        }
        if (ws == auto_imu::WaitStatus::kHangup) {
            device_removed = true;
            break;
        }
        if (ws == auto_imu::WaitStatus::kError) {
            loop_err = sys_err;
            break;
        }

        while (!g_stop) {
            std::size_t to_read = batch_buf.size();
            if (opts.max_samples > 0ULL) {
                if (total_read >= opts.max_samples) {
                    break;
                }
                const uint64_t rem = opts.max_samples - total_read;
                if (rem < to_read) {
                    to_read = static_cast<std::size_t>(rem);
                }
            }

            std::size_t n_read = 0U;
            const auto rs =
                dev.read_batch(batch_buf.data(), to_read, &n_read, &sys_err);
            if (rs == auto_imu::ReadStatus::kOk) {
                const uint64_t read_ts = auto_imu::now_monotonic_ns();
                pipeline.process_batch(batch_buf.data(), n_read, read_ts);
                total_read += n_read;
                if (opts.max_samples > 0ULL && total_read >= opts.max_samples) {
                    break;
                }
                if (n_read < to_read) {
                    break;
                }
            } else if (rs == auto_imu::ReadStatus::kWouldBlock ||
                       rs == auto_imu::ReadStatus::kInterrupted) {
                break;
            } else if (rs == auto_imu::ReadStatus::kDeviceRemoved) {
                device_removed = true;
                break;
            } else {
                loop_err = sys_err;
                break;
            }
        }

        if (device_removed || loop_err != 0) {
            break;
        }
        if (opts.max_samples > 0ULL && total_read >= opts.max_samples) {
            break;
        }
    }

    const uint64_t end_ns = auto_imu::now_monotonic_ns();

    auto_imu::DaemonReportData report;
    report.device_path = opts.device;
    report.config = cfg;
    report.device_removed = device_removed;
    report.rt_enabled = rt_enabled;
    report.rt_priority = opts.rt_prio;
    report.mlock_enabled = mlock_enabled;
    report.cpu_pinned = opts.cpu;
    report.batch_size = opts.batch_size;
    report.elapsed_sec =
        (end_ns >= start_ns) ? static_cast<double>(end_ns - start_ns) * 1e-9 : 0.0;
    report.pipeline = pipeline.snapshot();

    if (!device_removed) {
        report.has_client_stats = dev.get_client_stats(report.client_stats, &sys_err);
    }

    const std::string json = auto_imu::format_daemon_report_json(report);
    if (!opts.json_out.empty()) {
        if (opts.json_out == "-") {
            std::cout << json;
        } else {
            std::ofstream ofs(opts.json_out, std::ios::out | std::ios::trunc);
            if (!ofs) {
                std::cerr << "ERROR: Failed to write JSON report to "
                          << opts.json_out << "\n";
                return 1;
            }
            ofs << json;
            if (!ofs) {
                std::cerr << "ERROR: Failed while flushing JSON report to "
                          << opts.json_out << "\n";
                return 1;
            }
        }
    }

    if (!opts.quiet && opts.json_out != "-") {
        std::cout << std::fixed << std::setprecision(2)
                  << "auto_imu_daemon: filter="
                  << auto_imu::filter_type_to_string(report.pipeline.filter)
                  << " samples=" << report.pipeline.samples_processed
                  << " elapsed=" << report.elapsed_sec << "s"
                  << " roll=" << report.pipeline.last_attitude.roll_deg << "deg"
                  << " pitch=" << report.pipeline.last_attitude.pitch_deg << "deg"
                  << " p99_lat=" << report.pipeline.latency.p99_us << "us"
                  << " gaps=" << report.pipeline.faults.seq_gap_events
                  << " overruns="
                  << (report.has_client_stats ? report.client_stats.overruns : 0ULL)
                  << "\n";
    }

    if (loop_err != 0) {
        std::cerr << "ERROR: Streaming loop aborted: " << std::strerror(loop_err)
                  << " (errno=" << loop_err << ")\n";
        return 1;
    }
    return 0;
}
