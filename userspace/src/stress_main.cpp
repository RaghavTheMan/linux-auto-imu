// SPDX-License-Identifier: GPL-2.0
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/epoll.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "auto_imu/imu_device.hpp"
#include "auto_imu/json_report.hpp"
#include "auto_imu/rt_utils.hpp"
#include "auto_imu/uapi_contract.hpp"

namespace {

volatile std::sig_atomic_t g_alarm_fired = 0;

void handle_alarm(int /*sig*/) {
    g_alarm_fired = 1;
}

enum class StressMode {
    kMultiReader,
    kSlowConsumer,
    kIoctlStorm,
    kHoldOpen
};

enum class HoldWaitMode {
    kEpoll,
    kBlockingRead
};

struct StressOptions {
    std::string device = AUTO_IMU_DEFAULT_DEV_PATH;
    std::string json_out = "-";
    StressMode mode = StressMode::kMultiReader;
    bool has_rate = false;
    uint32_t rate_hz = AUTO_IMU_DEFAULT_RATE_HZ;
    double duration_sec = 2.0;

    // multi-reader / ioctl-storm
    uint32_t readers = 4U;
    uint32_t ioctl_threads = 4U;
    uint32_t max_rate_hz = 200U;

    // slow-consumer
    uint32_t fast_readers = 1U;
    uint32_t sleep_ms = 250U;
    uint32_t slow_batch = 4U;

    // hold-open
    HoldWaitMode wait_mode = HoldWaitMode::kEpoll;
    uint64_t warmup_samples = 4ULL;
    double timeout_sec = 15.0;
    std::string ready_file;

    bool show_help = false;
};

void print_usage(const char* argv0) {
    std::cout
        << "Usage: " << argv0 << " --mode=MODE [OPTIONS]\n"
        << "Modes:\n"
        << "  --mode=multi-reader    Concurrent multi-client epoll reader test\n"
        << "  --mode=slow-consumer   Slow consumer drop-newest overrun vs fast readers\n"
        << "  --mode=ioctl-storm     Concurrent readers + ioctl config/fault/stats storm\n"
        << "  --mode=hold-open       Hold open across sysfs unbind & verify ENODEV\n"
        << "Common options:\n"
        << "  --device=PATH          Device path (default: " << AUTO_IMU_DEFAULT_DEV_PATH << ")\n"
        << "  --json-out=PATH        JSON output path ('-' for stdout, default: '-')\n"
        << "  --rate=HZ              Configure rate_hz before test [50..1000]\n"
        << "  --duration=SEC         Test duration in seconds (default: 2.0)\n"
        << "Mode options:\n"
        << "  --readers=N            Reader threads (multi-reader / ioctl-storm, default: 4)\n"
        << "  --ioctl-threads=N      Ioctl threads (ioctl-storm, default: 4)\n"
        << "  --max-rate=HZ          Max rate used in ioctl-storm (default: 200)\n"
        << "  --fast-readers=N       Fast reader threads in slow-consumer (default: 1)\n"
        << "  --sleep-ms=MS          Slow reader sleep per batch (default: 250)\n"
        << "  --slow-batch=N         Slow reader batch samples per wake (default: 4)\n"
        << "  --wait-mode=MODE       epoll | blocking-read (hold-open, default: epoll)\n"
        << "  --warmup-samples=N     Warmup samples before ready signal (default: 4)\n"
        << "  --timeout=SEC          Hold-open wait timeout in seconds (default: 15.0)\n"
        << "  --ready-file=PATH      Create PATH once hold-open is ready for unbind\n"
        << "  -h, --help             Show this help message\n";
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

bool parse_args(int argc, char** argv, StressOptions& opts, std::string& err) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        std::string val;

        if (arg == "-h" || arg == "--help") {
            opts.show_help = true;
            return true;
        }
        if (starts_with(arg, "--device=", val)) {
            opts.device = val;
        } else if (starts_with(arg, "--json-out=", val)) {
            opts.json_out = val;
        } else if (starts_with(arg, "--mode=", val)) {
            if (val == "multi-reader") {
                opts.mode = StressMode::kMultiReader;
            } else if (val == "slow-consumer") {
                opts.mode = StressMode::kSlowConsumer;
            } else if (val == "ioctl-storm") {
                opts.mode = StressMode::kIoctlStorm;
            } else if (val == "hold-open") {
                opts.mode = StressMode::kHoldOpen;
            } else {
                err = "Invalid --mode: " + val;
                return false;
            }
        } else if (starts_with(arg, "--rate=", val)) {
            if (!parse_u32(val, opts.rate_hz) ||
                opts.rate_hz < AUTO_IMU_MIN_RATE_HZ ||
                opts.rate_hz > AUTO_IMU_MAX_RATE_HZ) {
                err = "Invalid --rate: " + val;
                return false;
            }
            opts.has_rate = true;
        } else if (starts_with(arg, "--duration=", val)) {
            if (!parse_double(val, opts.duration_sec) || opts.duration_sec <= 0.0) {
                err = "Invalid --duration: " + val;
                return false;
            }
        } else if (starts_with(arg, "--readers=", val)) {
            if (!parse_u32(val, opts.readers) || opts.readers == 0U || opts.readers > 64U) {
                err = "Invalid --readers: " + val;
                return false;
            }
        } else if (starts_with(arg, "--ioctl-threads=", val)) {
            if (!parse_u32(val, opts.ioctl_threads) || opts.ioctl_threads == 0U ||
                opts.ioctl_threads > 32U) {
                err = "Invalid --ioctl-threads: " + val;
                return false;
            }
        } else if (starts_with(arg, "--max-rate=", val)) {
            if (!parse_u32(val, opts.max_rate_hz) ||
                opts.max_rate_hz < AUTO_IMU_MIN_RATE_HZ ||
                opts.max_rate_hz > AUTO_IMU_MAX_RATE_HZ) {
                err = "Invalid --max-rate: " + val;
                return false;
            }
        } else if (starts_with(arg, "--fast-readers=", val)) {
            if (!parse_u32(val, opts.fast_readers) || opts.fast_readers > 15U) {
                err = "Invalid --fast-readers: " + val;
                return false;
            }
        } else if (starts_with(arg, "--sleep-ms=", val)) {
            if (!parse_u32(val, opts.sleep_ms) || opts.sleep_ms == 0U) {
                err = "Invalid --sleep-ms: " + val;
                return false;
            }
        } else if (starts_with(arg, "--slow-batch=", val)) {
            if (!parse_u32(val, opts.slow_batch) || opts.slow_batch == 0U ||
                opts.slow_batch > AUTO_IMU_CLIENT_FIFO_CAP) {
                err = "Invalid --slow-batch: " + val;
                return false;
            }
        } else if (starts_with(arg, "--wait-mode=", val)) {
            if (val == "epoll") {
                opts.wait_mode = HoldWaitMode::kEpoll;
            } else if (val == "blocking-read") {
                opts.wait_mode = HoldWaitMode::kBlockingRead;
            } else {
                err = "Invalid --wait-mode: " + val;
                return false;
            }
        } else if (starts_with(arg, "--warmup-samples=", val)) {
            if (!parse_u64(val, opts.warmup_samples)) {
                err = "Invalid --warmup-samples: " + val;
                return false;
            }
        } else if (starts_with(arg, "--timeout=", val)) {
            if (!parse_double(val, opts.timeout_sec) || opts.timeout_sec <= 0.0) {
                err = "Invalid --timeout: " + val;
                return false;
            }
        } else if (starts_with(arg, "--ready-file=", val)) {
            opts.ready_file = val;
        } else {
            err = "Unknown option: " + arg;
            return false;
        }
    }
    return true;
}

bool write_json_output(const std::string& path, const std::string& json) {
    if (path.empty() || path == "-") {
        std::cout << json;
        std::cout.flush();
        return true;
    }
    std::ofstream ofs(path, std::ios::out | std::ios::trunc);
    if (!ofs) {
        std::cerr << "ERROR: Cannot open --json-out=" << path << "\n";
        return false;
    }
    ofs << json;
    return static_cast<bool>(ofs);
}

struct ReaderResult {
    bool opened = false;
    int open_errno = 0;
    int read_errno = 0;
    uint64_t samples_read = 0;
    uint64_t seq_gaps = 0;
    uint64_t non_monotonic = 0;
    uint64_t first_seq = 0;
    uint64_t last_seq = 0;
    struct auto_imu_client_stats stats{};
    bool has_stats = false;
};

void run_fast_reader(const std::string& dev_path,
                     std::atomic<bool>& stop_flag,
                     ReaderResult& res) {
    auto_imu::ImuDevice dev;
    int err = 0;
    if (!dev.open(dev_path, true, &err)) {
        res.opened = false;
        res.open_errno = err;
        return;
    }
    res.opened = true;
    (void)dev.flush(&err);

    std::vector<struct auto_imu_sample> buf(64U);
    bool has_prev = false;
    uint64_t prev_seq = 0;

    while (!stop_flag.load(std::memory_order_acquire)) {
        uint32_t events = 0;
        const auto ws = dev.wait_readable(50, &events, &err);
        if (ws == auto_imu::WaitStatus::kTimeout ||
            ws == auto_imu::WaitStatus::kInterrupted) {
            continue;
        }
        if (ws == auto_imu::WaitStatus::kHangup) {
            res.read_errno = ENODEV;
            break;
        }
        if (ws == auto_imu::WaitStatus::kError) {
            res.read_errno = err;
            break;
        }

        while (!stop_flag.load(std::memory_order_acquire)) {
            std::size_t n_read = 0;
            const auto rs = dev.read_batch(buf.data(), buf.size(), &n_read, &err);
            if (rs == auto_imu::ReadStatus::kOk) {
                for (std::size_t i = 0; i < n_read; ++i) {
                    const uint64_t seq = buf[i].seq;
                    if (!has_prev) {
                        has_prev = true;
                        res.first_seq = seq;
                    } else if (seq > prev_seq + 1ULL) {
                        ++res.seq_gaps;
                    } else if (seq <= prev_seq) {
                        ++res.non_monotonic;
                    }
                    prev_seq = seq;
                    res.last_seq = seq;
                }
                res.samples_read += n_read;
                if (n_read < buf.size()) {
                    break;
                }
            } else if (rs == auto_imu::ReadStatus::kWouldBlock ||
                       rs == auto_imu::ReadStatus::kInterrupted) {
                break;
            } else if (rs == auto_imu::ReadStatus::kDeviceRemoved) {
                res.read_errno = ENODEV;
                break;
            } else {
                res.read_errno = err;
                break;
            }
        }
        if (res.read_errno != 0) {
            break;
        }
    }

    res.has_stats = dev.get_client_stats(res.stats, &err);
}

bool apply_optional_rate(const StressOptions& opts) {
    if (!opts.has_rate) {
        return true;
    }
    auto_imu::ImuDevice dev;
    int err = 0;
    if (!dev.open(opts.device, true, &err)) {
        std::cerr << "ERROR: Failed to open " << opts.device << ": "
                  << std::strerror(err) << "\n";
        return false;
    }
    struct auto_imu_config cfg{};
    if (!dev.get_config(cfg, &err)) {
        std::cerr << "ERROR: GET_CONFIG failed: " << std::strerror(err) << "\n";
        return false;
    }
    cfg.rate_hz = opts.rate_hz;
    cfg.reserved[0] = 0;
    cfg.reserved[1] = 0;
    if (!dev.set_config(cfg, &err)) {
        std::cerr << "ERROR: SET_CONFIG failed: " << std::strerror(err) << "\n";
        return false;
    }
    return true;
}

void write_client_stats_json(std::ostringstream& os,
                             const ReaderResult& r,
                             int indent) {
    const std::string pad(static_cast<std::size_t>(indent), ' ');
    os << "{\n"
       << pad << "  \"opened\": " << (r.opened ? "true" : "false") << ",\n"
       << pad << "  \"open_errno\": " << r.open_errno << ",\n"
       << pad << "  \"read_errno\": " << r.read_errno << ",\n"
       << pad << "  \"samples_read\": " << r.samples_read << ",\n"
       << pad << "  \"seq_gaps\": " << r.seq_gaps << ",\n"
       << pad << "  \"non_monotonic\": " << r.non_monotonic << ",\n"
       << pad << "  \"first_seq\": " << r.first_seq << ",\n"
       << pad << "  \"last_seq\": " << r.last_seq << ",\n"
       << pad << "  \"enqueued\": " << r.stats.enqueued << ",\n"
       << pad << "  \"ioctl_read_samples\": " << r.stats.read_samples << ",\n"
       << pad << "  \"overruns\": " << r.stats.overruns << ",\n"
       << pad << "  \"fifo_used\": " << r.stats.fifo_used << ",\n"
       << pad << "  \"fifo_cap\": " << r.stats.fifo_cap << "\n"
       << pad << "}";
}

int run_multi_reader(const StressOptions& opts) {
    if (!apply_optional_rate(opts)) {
        return 1;
    }

    std::vector<ReaderResult> results(opts.readers);
    std::vector<std::thread> threads;
    threads.reserve(opts.readers);
    std::atomic<bool> stop{false};

    const uint64_t t0 = auto_imu::now_monotonic_ns();
    for (uint32_t i = 0; i < opts.readers; ++i) {
        threads.emplace_back([&, i]() {
            run_fast_reader(opts.device, stop, results[i]);
        });
    }

    const uint64_t dur_ns = static_cast<uint64_t>(opts.duration_sec * 1e9);
    while (auto_imu::now_monotonic_ns() - t0 < dur_ns) {
        ::usleep(20000);
    }
    stop.store(true, std::memory_order_release);
    for (auto& t : threads) {
        t.join();
    }
    const double elapsed =
        static_cast<double>(auto_imu::now_monotonic_ns() - t0) * 1e-9;

    uint32_t opened_count = 0;
    uint32_t ebusy_count = 0;
    uint64_t total_samples = 0;
    uint64_t total_seq_gaps = 0;
    uint64_t total_overruns = 0;
    for (const auto& r : results) {
        if (r.opened) {
            ++opened_count;
        } else if (r.open_errno == EBUSY) {
            ++ebusy_count;
        }
        total_samples += r.samples_read;
        total_seq_gaps += r.seq_gaps;
        total_overruns += r.stats.overruns;
    }

    std::ostringstream os;
    os << std::fixed << std::setprecision(3);
    os << "{\n"
       << "  \"mode\": \"multi-reader\",\n"
       << "  \"device\": \"" << auto_imu::json_escape(opts.device) << "\",\n"
       << "  \"elapsed_sec\": " << elapsed << ",\n"
       << "  \"readers_requested\": " << opts.readers << ",\n"
       << "  \"readers_opened\": " << opened_count << ",\n"
       << "  \"ebusy_count\": " << ebusy_count << ",\n"
       << "  \"total_samples\": " << total_samples << ",\n"
       << "  \"total_seq_gaps\": " << total_seq_gaps << ",\n"
       << "  \"total_overruns\": " << total_overruns << ",\n"
       << "  \"per_reader\": [\n";
    for (std::size_t i = 0; i < results.size(); ++i) {
        os << "    ";
        write_client_stats_json(os, results[i], 4);
        if (i + 1U < results.size()) {
            os << ",";
        }
        os << "\n";
    }
    os << "  ]\n}\n";

    if (!write_json_output(opts.json_out, os.str())) {
        return 1;
    }
    return (opened_count > 0U && total_samples > 0ULL) ? 0 : 1;
}

int run_slow_consumer(const StressOptions& opts) {
    if (!apply_optional_rate(opts)) {
        return 1;
    }

    ReaderResult slow_res;
    std::vector<ReaderResult> fast_res(opts.fast_readers);
    std::vector<std::thread> fast_threads;
    fast_threads.reserve(opts.fast_readers);
    std::atomic<bool> stop{false};

    const uint64_t t0 = auto_imu::now_monotonic_ns();
    for (uint32_t i = 0; i < opts.fast_readers; ++i) {
        fast_threads.emplace_back([&, i]() {
            run_fast_reader(opts.device, stop, fast_res[i]);
        });
    }

    std::thread slow_thread([&]() {
        auto_imu::ImuDevice dev;
        int err = 0;
        if (!dev.open(opts.device, true, &err)) {
            slow_res.opened = false;
            slow_res.open_errno = err;
            return;
        }
        slow_res.opened = true;
        (void)dev.flush(&err);

        std::vector<struct auto_imu_sample> buf(opts.slow_batch);
        bool has_prev = false;
        uint64_t prev_seq = 0;

        while (!stop.load(std::memory_order_acquire)) {
            ::usleep(opts.sleep_ms * 1000U);
            if (stop.load(std::memory_order_acquire)) {
                break;
            }
            std::size_t n_read = 0;
            const auto rs = dev.read_batch(buf.data(), buf.size(), &n_read, &err);
            if (rs == auto_imu::ReadStatus::kOk) {
                for (std::size_t i = 0; i < n_read; ++i) {
                    const uint64_t seq = buf[i].seq;
                    if (!has_prev) {
                        has_prev = true;
                        slow_res.first_seq = seq;
                    } else if (seq > prev_seq + 1ULL) {
                        ++slow_res.seq_gaps;
                    } else if (seq <= prev_seq) {
                        ++slow_res.non_monotonic;
                    }
                    prev_seq = seq;
                    slow_res.last_seq = seq;
                }
                slow_res.samples_read += n_read;
            } else if (rs == auto_imu::ReadStatus::kDeviceRemoved) {
                slow_res.read_errno = ENODEV;
                break;
            } else if (rs != auto_imu::ReadStatus::kWouldBlock &&
                       rs != auto_imu::ReadStatus::kInterrupted) {
                slow_res.read_errno = err;
                break;
            }
        }
        slow_res.has_stats = dev.get_client_stats(slow_res.stats, &err);
    });

    const uint64_t dur_ns = static_cast<uint64_t>(opts.duration_sec * 1e9);
    while (auto_imu::now_monotonic_ns() - t0 < dur_ns) {
        ::usleep(20000);
    }
    stop.store(true, std::memory_order_release);
    slow_thread.join();
    for (auto& t : fast_threads) {
        t.join();
    }
    const double elapsed =
        static_cast<double>(auto_imu::now_monotonic_ns() - t0) * 1e-9;

    uint64_t fast_samples = 0;
    uint64_t fast_gaps = 0;
    uint64_t fast_overruns = 0;
    for (const auto& r : fast_res) {
        fast_samples += r.samples_read;
        fast_gaps += r.seq_gaps;
        fast_overruns += r.stats.overruns;
    }
    const bool drop_newest_ok = slow_res.opened && (slow_res.stats.overruns > 0ULL);

    std::ostringstream os;
    os << std::fixed << std::setprecision(3);
    os << "{\n"
       << "  \"mode\": \"slow-consumer\",\n"
       << "  \"device\": \"" << auto_imu::json_escape(opts.device) << "\",\n"
       << "  \"elapsed_sec\": " << elapsed << ",\n"
       << "  \"drop_newest_verified\": " << (drop_newest_ok ? "true" : "false") << ",\n"
       << "  \"slow_client\": ";
    write_client_stats_json(os, slow_res, 2);
    os << ",\n"
       << "  \"fast_clients\": {\n"
       << "    \"count\": " << opts.fast_readers << ",\n"
       << "    \"total_samples\": " << fast_samples << ",\n"
       << "    \"total_seq_gaps\": " << fast_gaps << ",\n"
       << "    \"total_overruns\": " << fast_overruns << ",\n"
       << "    \"clients\": [\n";
    for (std::size_t i = 0; i < fast_res.size(); ++i) {
        os << "      ";
        write_client_stats_json(os, fast_res[i], 6);
        if (i + 1U < fast_res.size()) {
            os << ",";
        }
        os << "\n";
    }
    os << "    ]\n  }\n}\n";

    if (!write_json_output(opts.json_out, os.str())) {
        return 1;
    }
    return (slow_res.opened && (opts.fast_readers == 0U || fast_samples > 0ULL)) ? 0 : 1;
}

int run_ioctl_storm(const StressOptions& opts) {
    auto_imu::ImuDevice ctrl_dev;
    int sys_err = 0;
    if (!ctrl_dev.open(opts.device, true, &sys_err)) {
        std::cerr << "ERROR: Failed to open " << opts.device << ": "
                  << std::strerror(sys_err) << "\n";
        return 1;
    }
    struct auto_imu_config saved_cfg{};
    if (!ctrl_dev.get_config(saved_cfg, &sys_err)) {
        std::cerr << "ERROR: GET_CONFIG failed: " << std::strerror(sys_err) << "\n";
        return 1;
    }

    std::vector<ReaderResult> reader_res(opts.readers);
    std::vector<std::thread> threads;
    std::atomic<bool> stop{false};
    std::atomic<uint64_t> ioctl_ops{0};
    std::atomic<uint64_t> ioctl_errors{0};
    std::atomic<uint64_t> invalid_rejected{0};

    const uint64_t t0 = auto_imu::now_monotonic_ns();

    for (uint32_t i = 0; i < opts.readers; ++i) {
        threads.emplace_back([&, i]() {
            run_fast_reader(opts.device, stop, reader_res[i]);
        });
    }

    const uint32_t min_r = AUTO_IMU_MIN_RATE_HZ;
    const uint32_t max_r = std::max(min_r, opts.max_rate_hz);

    for (uint32_t i = 0; i < opts.ioctl_threads; ++i) {
        threads.emplace_back([&, i]() {
            auto_imu::ImuDevice dev;
            int err = 0;
            if (!dev.open(opts.device, true, &err)) {
                ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                return;
            }
            uint32_t step = i;
            while (!stop.load(std::memory_order_acquire)) {
                struct auto_imu_config cfg{};
                if (dev.get_config(cfg, &err)) {
                    ioctl_ops.fetch_add(1ULL, std::memory_order_relaxed);
                } else {
                    ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }

                cfg.rate_hz = (step % 2U == 0U) ? min_r : max_r;
                cfg.accel_range_idx = step % AUTO_IMU_ACCEL_RANGE_MAX;
                cfg.gyro_range_idx = step % AUTO_IMU_GYRO_RANGE_MAX;
                cfg.profile = step % AUTO_IMU_PROFILE_MAX;
                cfg.fault_mask = (step % 5U == 0U) ? AUTO_IMU_FAULT_HIGH_G : AUTO_IMU_FAULT_NONE;
                cfg.noise_level = (step * 7U) % (AUTO_IMU_MAX_NOISE_LEVEL + 1U);
                cfg.reserved[0] = 0U;
                cfg.reserved[1] = 0U;
                if (dev.set_config(cfg, &err)) {
                    ioctl_ops.fetch_add(1ULL, std::memory_order_relaxed);
                } else {
                    ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }

                struct auto_imu_client_stats st{};
                if (dev.get_client_stats(st, &err)) {
                    ioctl_ops.fetch_add(1ULL, std::memory_order_relaxed);
                } else {
                    ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }

                if (dev.flush(&err)) {
                    ioctl_ops.fetch_add(1ULL, std::memory_order_relaxed);
                } else {
                    ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }

                if (dev.inject_fault(AUTO_IMU_FAULT_NONE, &err)) {
                    ioctl_ops.fetch_add(1ULL, std::memory_order_relaxed);
                } else {
                    ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }

                // Negative test: invalid rate must return EINVAL cleanly.
                struct auto_imu_config bad_cfg = cfg;
                bad_cfg.rate_hz = 99999U;
                if (!dev.set_config(bad_cfg, &err) && err == EINVAL) {
                    invalid_rejected.fetch_add(1ULL, std::memory_order_relaxed);
                } else {
                    ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }

                if (step % 10U == 0U) {
                    if (dev.reset_stats(&err)) {
                        ioctl_ops.fetch_add(1ULL, std::memory_order_relaxed);
                    } else {
                        ioctl_errors.fetch_add(1ULL, std::memory_order_relaxed);
                    }
                }

                ++step;
                ::usleep(5000);
            }
        });
    }

    const uint64_t dur_ns = static_cast<uint64_t>(opts.duration_sec * 1e9);
    while (auto_imu::now_monotonic_ns() - t0 < dur_ns) {
        ::usleep(20000);
    }
    stop.store(true, std::memory_order_release);
    for (auto& t : threads) {
        t.join();
    }
    const double elapsed =
        static_cast<double>(auto_imu::now_monotonic_ns() - t0) * 1e-9;

    // Restore original config cleanly
    saved_cfg.reserved[0] = 0;
    saved_cfg.reserved[1] = 0;
    (void)ctrl_dev.set_config(saved_cfg, &sys_err);

    uint64_t samples_read = 0;
    for (const auto& r : reader_res) {
        samples_read += r.samples_read;
    }

    std::ostringstream os;
    os << std::fixed << std::setprecision(3);
    os << "{\n"
       << "  \"mode\": \"ioctl-storm\",\n"
       << "  \"device\": \"" << auto_imu::json_escape(opts.device) << "\",\n"
       << "  \"elapsed_sec\": " << elapsed << ",\n"
       << "  \"readers\": " << opts.readers << ",\n"
       << "  \"ioctl_threads\": " << opts.ioctl_threads << ",\n"
       << "  \"ioctl_ops\": " << ioctl_ops.load() << ",\n"
       << "  \"ioctl_errors\": " << ioctl_errors.load() << ",\n"
       << "  \"invalid_ioctl_rejected\": " << invalid_rejected.load() << ",\n"
       << "  \"samples_read\": " << samples_read << "\n"
       << "}\n";

    if (!write_json_output(opts.json_out, os.str())) {
        return 1;
    }
    return (ioctl_errors.load() == 0ULL && ioctl_ops.load() > 0ULL) ? 0 : 1;
}

void signal_hold_ready(const StressOptions& opts) {
    if (!opts.ready_file.empty()) {
        const std::string tmp = opts.ready_file + ".tmp";
        std::ofstream ofs(tmp, std::ios::out | std::ios::trunc);
        if (ofs) {
            ofs << "ready\n";
            ofs.close();
            std::rename(tmp.c_str(), opts.ready_file.c_str());
        }
    }
    std::cerr << "HOLD_OPEN_READY\n";
    std::cerr.flush();
}

int run_hold_open(const StressOptions& opts) {
    if (!apply_optional_rate(opts)) {
        return 1;
    }

    const bool use_epoll = (opts.wait_mode == HoldWaitMode::kEpoll);
    bool epoll_hup = false;
    bool epoll_err = false;
    bool read_enodev = false;
    bool post_unbind_ioctl_enodev = false;
    bool timed_out = false;
    int read_errno = 0;
    int post_ioctl_errno = 0;
    uint64_t warmup_read = 0;
    uint64_t total_read = 0;

    const uint64_t t0 = auto_imu::now_monotonic_ns();
    const uint64_t timeout_ns = static_cast<uint64_t>(opts.timeout_sec * 1e9);

    if (use_epoll) {
        auto_imu::ImuDevice dev;
        int err = 0;
        if (!dev.open(opts.device, true, &err)) {
            std::cerr << "ERROR: Failed to open " << opts.device << ": "
                      << std::strerror(err) << "\n";
            return 1;
        }
        std::vector<struct auto_imu_sample> buf(64U);

        while (warmup_read < opts.warmup_samples) {
            if (auto_imu::now_monotonic_ns() - t0 >= timeout_ns) {
                timed_out = true;
                break;
            }
            uint32_t events = 0;
            const auto ws = dev.wait_readable(100, &events, &err);
            if (ws == auto_imu::WaitStatus::kTimeout ||
                ws == auto_imu::WaitStatus::kInterrupted) {
                continue;
            }
            if (ws == auto_imu::WaitStatus::kHangup) {
                epoll_hup = (events & EPOLLHUP) != 0U;
                epoll_err = (events & EPOLLERR) != 0U;
                read_enodev = true;
                read_errno = ENODEV;
                break;
            }
            if (ws == auto_imu::WaitStatus::kError) {
                read_errno = err;
                break;
            }
            std::size_t n_read = 0;
            const auto rs = dev.read_batch(buf.data(), buf.size(), &n_read, &err);
            if (rs == auto_imu::ReadStatus::kOk) {
                warmup_read += n_read;
                total_read += n_read;
            } else if (rs == auto_imu::ReadStatus::kDeviceRemoved) {
                read_enodev = true;
                read_errno = ENODEV;
                break;
            } else if (rs != auto_imu::ReadStatus::kWouldBlock &&
                       rs != auto_imu::ReadStatus::kInterrupted) {
                read_errno = err;
                break;
            }
        }

        if (!timed_out && !read_enodev) {
            signal_hold_ready(opts);
            while (true) {
                if (auto_imu::now_monotonic_ns() - t0 >= timeout_ns) {
                    timed_out = true;
                    break;
                }
                uint32_t events = 0;
                const auto ws = dev.wait_readable(100, &events, &err);
                if ((events & EPOLLHUP) != 0U) {
                    epoll_hup = true;
                }
                if ((events & EPOLLERR) != 0U) {
                    epoll_err = true;
                }
                if (ws == auto_imu::WaitStatus::kTimeout ||
                    ws == auto_imu::WaitStatus::kInterrupted) {
                    continue;
                }
                if (ws == auto_imu::WaitStatus::kError) {
                    read_errno = err;
                    break;
                }

                // Drain any remaining FIFO samples until driver returns -ENODEV.
                bool done = false;
                while (true) {
                    std::size_t n_read = 0;
                    const auto rs = dev.read_batch(buf.data(), buf.size(), &n_read, &err);
                    if (rs == auto_imu::ReadStatus::kOk) {
                        total_read += n_read;
                        if (n_read < buf.size()) {
                            break;
                        }
                    } else if (rs == auto_imu::ReadStatus::kWouldBlock ||
                               rs == auto_imu::ReadStatus::kInterrupted) {
                        break;
                    } else if (rs == auto_imu::ReadStatus::kDeviceRemoved) {
                        read_enodev = true;
                        read_errno = ENODEV;
                        done = true;
                        break;
                    } else {
                        read_errno = err;
                        done = true;
                        break;
                    }
                }
                if (done || ws == auto_imu::WaitStatus::kHangup) {
                    if (!read_enodev) {
                        std::size_t n_read = 0;
                        const auto rs = dev.read_batch(buf.data(), buf.size(), &n_read, &err);
                        if (rs == auto_imu::ReadStatus::kDeviceRemoved) {
                            read_enodev = true;
                            read_errno = ENODEV;
                        }
                    }
                    if (!epoll_hup || !epoll_err) {
                        uint32_t post_events = 0;
                        (void)dev.wait_readable(50, &post_events, &err);
                        if ((post_events & EPOLLHUP) != 0U) {
                            epoll_hup = true;
                        }
                        if ((post_events & EPOLLERR) != 0U) {
                            epoll_err = true;
                        }
                    }
                    break;
                }
            }
        }

        struct auto_imu_config cfg{};
        if (!dev.get_config(cfg, &post_ioctl_errno) && post_ioctl_errno == ENODEV) {
            post_unbind_ioctl_enodev = true;
        }
    } else {
        // Blocking read() mode: uses SIGALRM (without SA_RESTART) as safety timeout.
        const int fd = ::open(opts.device.c_str(), O_RDONLY | O_CLOEXEC);
        if (fd < 0) {
            const int err = errno;
            std::cerr << "ERROR: Failed to open " << opts.device << ": "
                      << std::strerror(err) << "\n";
            return 1;
        }

        struct sigaction sa{};
        sa.sa_handler = handle_alarm;
        sigemptyset(&sa.sa_mask);
        sa.sa_flags = 0;
        struct sigaction old_sa{};
        ::sigaction(SIGALRM, &sa, &old_sa);
        g_alarm_fired = 0;

        struct itimerval itv{};
        const long sec = static_cast<long>(opts.timeout_sec);
        const long usec = static_cast<long>((opts.timeout_sec - static_cast<double>(sec)) * 1e6);
        itv.it_value.tv_sec = sec;
        itv.it_value.tv_usec = usec;
        ::setitimer(ITIMER_REAL, &itv, nullptr);

        std::vector<struct auto_imu_sample> buf(16U);
        while (warmup_read < opts.warmup_samples) {
            if (g_alarm_fired || (auto_imu::now_monotonic_ns() - t0 >= timeout_ns)) {
                timed_out = true;
                break;
            }
            const ssize_t n = ::read(fd, buf.data(), buf.size() * sizeof(struct auto_imu_sample));
            if (n > 0) {
                const uint64_t cnt =
                    static_cast<uint64_t>(n) / sizeof(struct auto_imu_sample);
                warmup_read += cnt;
                total_read += cnt;
            } else if (n < 0 && errno == EINTR) {
                continue;
            } else if (n < 0 && errno == ENODEV) {
                read_enodev = true;
                read_errno = ENODEV;
                break;
            } else {
                read_errno = (n < 0) ? errno : EIO;
                break;
            }
        }

        if (!timed_out && !read_enodev) {
            signal_hold_ready(opts);
            while (true) {
                if (g_alarm_fired || (auto_imu::now_monotonic_ns() - t0 >= timeout_ns)) {
                    timed_out = true;
                    break;
                }
                const ssize_t n =
                    ::read(fd, buf.data(), buf.size() * sizeof(struct auto_imu_sample));
                if (n > 0) {
                    total_read +=
                        static_cast<uint64_t>(n) / sizeof(struct auto_imu_sample);
                } else if (n < 0 && errno == EINTR) {
                    continue;
                } else if (n < 0 && errno == ENODEV) {
                    read_enodev = true;
                    read_errno = ENODEV;
                    break;
                } else {
                    read_errno = (n < 0) ? errno : EIO;
                    break;
                }
            }
        }

        struct itimerval zero_itv{};
        ::setitimer(ITIMER_REAL, &zero_itv, nullptr);
        ::sigaction(SIGALRM, &old_sa, nullptr);

        struct auto_imu_config cfg{};
        if (::ioctl(fd, AUTO_IMU_IOC_GET_CONFIG, &cfg) != 0) {
            post_ioctl_errno = errno;
            if (post_ioctl_errno == ENODEV) {
                post_unbind_ioctl_enodev = true;
            }
        }
        ::close(fd);
    }

    const double elapsed =
        static_cast<double>(auto_imu::now_monotonic_ns() - t0) * 1e-9;

    std::ostringstream os;
    os << std::fixed << std::setprecision(3);
    os << "{\n"
       << "  \"mode\": \"hold-open\",\n"
       << "  \"wait_mode\": \"" << (use_epoll ? "epoll" : "blocking-read") << "\",\n"
       << "  \"device\": \"" << auto_imu::json_escape(opts.device) << "\",\n"
       << "  \"elapsed_sec\": " << elapsed << ",\n"
       << "  \"warmup_samples\": " << warmup_read << ",\n"
       << "  \"total_samples_read\": " << total_read << ",\n"
       << "  \"epoll_hup\": " << (epoll_hup ? "true" : "false") << ",\n"
       << "  \"epoll_err\": " << (epoll_err ? "true" : "false") << ",\n"
       << "  \"read_errno\": " << read_errno << ",\n"
       << "  \"read_enodev\": " << (read_enodev ? "true" : "false") << ",\n"
       << "  \"post_unbind_ioctl_errno\": " << post_ioctl_errno << ",\n"
       << "  \"post_unbind_ioctl_enodev\": "
       << (post_unbind_ioctl_enodev ? "true" : "false") << ",\n"
       << "  \"timed_out\": " << (timed_out ? "true" : "false") << "\n"
       << "}\n";

    if (!write_json_output(opts.json_out, os.str())) {
        return 1;
    }

    const bool ok = !timed_out && read_enodev && post_unbind_ioctl_enodev &&
                    (!use_epoll || (epoll_hup && epoll_err));
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    StressOptions opts;
    std::string err;
    if (!parse_args(argc, argv, opts, err)) {
        std::cerr << "ERROR: " << err << "\n";
        print_usage(argv[0]);
        return 2;
    }
    if (opts.show_help) {
        print_usage(argv[0]);
        return 0;
    }

    switch (opts.mode) {
        case StressMode::kMultiReader:
            return run_multi_reader(opts);
        case StressMode::kSlowConsumer:
            return run_slow_consumer(opts);
        case StressMode::kIoctlStorm:
            return run_ioctl_storm(opts);
        case StressMode::kHoldOpen:
            return run_hold_open(opts);
    }
    return 1;
}
