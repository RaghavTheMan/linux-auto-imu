// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/rt_utils.hpp"

#include <cerrno>
#include <cstring>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>

namespace auto_imu {

namespace {

std::string errno_message(const char* prefix, int err) {
    return std::string(prefix) + ": " + std::strerror(err) + " (errno=" +
           std::to_string(err) + ")";
}

}  // namespace

uint64_t now_monotonic_ns() noexcept {
    struct timespec ts{};
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0U;
    }
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

bool apply_rt_priority(int prio, std::string* err_out) {
    if (prio <= 0 || prio > 99) {
        if (err_out != nullptr) {
            *err_out = "RT priority must be in [1, 99]";
        }
        return false;
    }
    struct sched_param sp{};
    sp.sched_priority = prio;
    if (::sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
        if (err_out != nullptr) {
            *err_out = errno_message("sched_setscheduler(SCHED_FIFO) failed", errno);
        }
        return false;
    }
    return true;
}

bool lock_memory(std::string* err_out) {
    if (::mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        if (err_out != nullptr) {
            *err_out = errno_message("mlockall(MCL_CURRENT|MCL_FUTURE) failed", errno);
        }
        return false;
    }
    return true;
}

bool pin_to_cpu(int cpu_id, std::string* err_out) {
    if (cpu_id < 0 || cpu_id >= CPU_SETSIZE) {
        if (err_out != nullptr) {
            *err_out = "CPU id out of range";
        }
        return false;
    }
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(static_cast<std::size_t>(cpu_id), &cpuset);
    if (::sched_setaffinity(0, sizeof(cpuset), &cpuset) != 0) {
        if (err_out != nullptr) {
            *err_out = errno_message("sched_setaffinity failed", errno);
        }
        return false;
    }
    return true;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void pre_fault_stack(std::size_t bytes) noexcept {
    constexpr std::size_t kMaxTouch = 64U * 1024U;
    const std::size_t limit = (bytes < kMaxTouch) ? bytes : kMaxTouch;
    volatile unsigned char buf[kMaxTouch];
    for (std::size_t i = 0; i < limit; i += 4096U) {
        buf[i] = 0;
    }
    if (limit > 0U) {
        buf[limit - 1U] = 0;
        (void)buf[limit - 1U];
    }
}

}  // namespace auto_imu
