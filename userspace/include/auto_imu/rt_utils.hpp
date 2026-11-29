// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace auto_imu {

uint64_t now_monotonic_ns() noexcept;

bool apply_rt_priority(int prio, std::string* err_out = nullptr);
bool lock_memory(std::string* err_out = nullptr);
bool pin_to_cpu(int cpu_id, std::string* err_out = nullptr);
void pre_fault_stack(std::size_t bytes = 64U * 1024U) noexcept;

}  // namespace auto_imu
