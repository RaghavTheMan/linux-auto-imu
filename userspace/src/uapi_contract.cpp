// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/uapi_contract.hpp"

#include <cctype>
#include <cstdlib>

namespace auto_imu {

namespace {

std::string to_lower_trimmed(const std::string& in) {
    std::size_t start = 0;
    while (start < in.size() &&
           std::isspace(static_cast<unsigned char>(in[start]))) {
        ++start;
    }
    std::size_t end = in.size();
    while (end > start &&
           std::isspace(static_cast<unsigned char>(in[end - 1]))) {
        --end;
    }
    std::string out;
    out.reserve(end - start);
    for (std::size_t i = start; i < end; ++i) {
        out.push_back(
            static_cast<char>(std::tolower(static_cast<unsigned char>(in[i]))));
    }
    return out;
}

bool parse_u32_strict(const std::string& text, uint32_t& out) noexcept {
    if (text.empty()) {
        return false;
    }
    char* endptr = nullptr;
    const unsigned long val = std::strtoul(text.c_str(), &endptr, 0);
    if (endptr == text.c_str() || *endptr != '\0' || val > 0xFFFFFFFFUL) {
        return false;
    }
    out = static_cast<uint32_t>(val);
    return true;
}

}  // namespace

DecodedSample decode_sample(const struct auto_imu_sample& raw) noexcept {
    DecodedSample d{};
    d.timestamp_ns = raw.timestamp_ns;
    d.seq = raw.seq;
    d.flags = raw.flags;
    d.accel_range_idx = AUTO_IMU_GET_ACCEL_RANGE(raw.flags);
    d.gyro_range_idx = AUTO_IMU_GET_GYRO_RANGE(raw.flags);
    d.profile = AUTO_IMU_GET_PROFILE(raw.flags);

    const double a_scale = accel_lsb_per_g(d.accel_range_idx);
    const double g_fs = gyro_fs_dps(d.gyro_range_idx);
    for (int i = 0; i < 3; ++i) {
        d.accel_g[i] = static_cast<double>(raw.accel[i]) / a_scale;
        d.gyro_dps[i] = (static_cast<double>(raw.gyro[i]) * g_fs) / 32768.0;
    }

    d.clipped = (raw.flags & AUTO_IMU_SFLAG_CLIPPED) != 0U;
    d.fault_sat = (raw.flags & AUTO_IMU_SFLAG_FAULT_SAT) != 0U;
    d.fault_stuck = (raw.flags & AUTO_IMU_SFLAG_FAULT_STUCK) != 0U;
    d.fault_impact = (raw.flags & AUTO_IMU_SFLAG_FAULT_IMPACT) != 0U;
    return d;
}

const char* profile_to_string(uint32_t profile) noexcept {
    switch (profile) {
        case AUTO_IMU_PROFILE_IDLE:
            return "idle";
        case AUTO_IMU_PROFILE_CONST_ACCEL:
            return "const_accel";
        case AUTO_IMU_PROFILE_CORNERING:
            return "cornering";
        case AUTO_IMU_PROFILE_VIBRATION:
            return "vibration";
        case AUTO_IMU_PROFILE_HARD_BRAKE:
            return "hard_brake";
        default:
            return "unknown";
    }
}

bool parse_profile(const std::string& text, uint32_t& out_profile) noexcept {
    try {
        const std::string s = to_lower_trimmed(text);
        if (s == "idle") {
            out_profile = AUTO_IMU_PROFILE_IDLE;
            return true;
        }
        if (s == "const_accel") {
            out_profile = AUTO_IMU_PROFILE_CONST_ACCEL;
            return true;
        }
        if (s == "cornering") {
            out_profile = AUTO_IMU_PROFILE_CORNERING;
            return true;
        }
        if (s == "vibration") {
            out_profile = AUTO_IMU_PROFILE_VIBRATION;
            return true;
        }
        if (s == "hard_brake") {
            out_profile = AUTO_IMU_PROFILE_HARD_BRAKE;
            return true;
        }
        uint32_t num = 0;
        if (parse_u32_strict(s, num) && num < AUTO_IMU_PROFILE_MAX) {
            out_profile = num;
            return true;
        }
    } catch (...) {
        return false;
    }
    return false;
}

uint32_t accel_range_g(uint32_t accel_range_idx) noexcept {
    return 2U << (accel_range_idx & 0x3U);
}

bool parse_accel_range_g(const std::string& text, uint32_t& out_idx) noexcept {
    try {
        const std::string s = to_lower_trimmed(text);
        if (s == "2" || s == "2g") {
            out_idx = AUTO_IMU_ACCEL_RANGE_2G;
            return true;
        }
        if (s == "4" || s == "4g") {
            out_idx = AUTO_IMU_ACCEL_RANGE_4G;
            return true;
        }
        if (s == "8" || s == "8g") {
            out_idx = AUTO_IMU_ACCEL_RANGE_8G;
            return true;
        }
        if (s == "16" || s == "16g") {
            out_idx = AUTO_IMU_ACCEL_RANGE_16G;
            return true;
        }
    } catch (...) {
        return false;
    }
    return false;
}

uint32_t gyro_range_dps(uint32_t gyro_range_idx) noexcept {
    return 250U << (gyro_range_idx & 0x3U);
}

bool parse_gyro_range_dps(const std::string& text, uint32_t& out_idx) noexcept {
    try {
        const std::string s = to_lower_trimmed(text);
        if (s == "250" || s == "250dps") {
            out_idx = AUTO_IMU_GYRO_RANGE_250DPS;
            return true;
        }
        if (s == "500" || s == "500dps") {
            out_idx = AUTO_IMU_GYRO_RANGE_500DPS;
            return true;
        }
        if (s == "1000" || s == "1000dps") {
            out_idx = AUTO_IMU_GYRO_RANGE_1000DPS;
            return true;
        }
        if (s == "2000" || s == "2000dps") {
            out_idx = AUTO_IMU_GYRO_RANGE_2000DPS;
            return true;
        }
    } catch (...) {
        return false;
    }
    return false;
}

bool parse_fault_mask(const std::string& text, uint32_t& out_mask) noexcept {
    try {
        const std::string s = to_lower_trimmed(text);
        if (s.empty()) {
            return false;
        }
        if (s == "none" || s == "0") {
            out_mask = AUTO_IMU_FAULT_NONE;
            return true;
        }

        uint32_t numeric = 0;
        if (parse_u32_strict(s, numeric)) {
            if ((numeric & ~AUTO_IMU_FAULT_VALID_MASK) != 0U) {
                return false;
            }
            out_mask = numeric;
            return true;
        }

        uint32_t mask = 0;
        std::size_t pos = 0;
        while (pos <= s.size()) {
            const std::size_t comma = s.find(',', pos);
            const std::string tok = to_lower_trimmed(
                comma == std::string::npos ? s.substr(pos)
                                           : s.substr(pos, comma - pos));
            if (tok == "none") {
                // no-op bit
            } else if (tok == "saturation" || tok == "sat") {
                mask |= AUTO_IMU_FAULT_SATURATION;
            } else if (tok == "stuck") {
                mask |= AUTO_IMU_FAULT_STUCK;
            } else if (tok == "high_g" || tok == "high-g" || tok == "impact") {
                mask |= AUTO_IMU_FAULT_HIGH_G;
            } else if (tok == "all") {
                mask |= AUTO_IMU_FAULT_VALID_MASK;
            } else {
                return false;
            }

            if (comma == std::string::npos) {
                break;
            }
            pos = comma + 1;
        }
        out_mask = mask;
        return true;
    } catch (...) {
        return false;
    }
}

}  // namespace auto_imu
