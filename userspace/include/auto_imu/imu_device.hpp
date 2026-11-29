// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "auto_imu.h"

namespace auto_imu {

enum class WaitStatus {
    kReady = 0,
    kTimeout,
    kHangup,
    kInterrupted,
    kError
};

enum class ReadStatus {
    kOk = 0,
    kWouldBlock,
    kDeviceRemoved,
    kInterrupted,
    kError
};

class ImuDevice {
   public:
    ImuDevice() noexcept = default;
    ~ImuDevice();

    ImuDevice(const ImuDevice&) = delete;
    ImuDevice& operator=(const ImuDevice&) = delete;

    ImuDevice(ImuDevice&& other) noexcept;
    ImuDevice& operator=(ImuDevice&& other) noexcept;

    bool open(const std::string& path = AUTO_IMU_DEFAULT_DEV_PATH,
              bool nonblock = true,
              int* err_out = nullptr);
    void close() noexcept;

    bool is_open() const noexcept { return dev_fd_ >= 0; }
    int fd() const noexcept { return dev_fd_; }
    int epoll_fd() const noexcept { return epoll_fd_; }

    WaitStatus wait_readable(int timeout_ms,
                             uint32_t* events_out = nullptr,
                             int* err_out = nullptr) const noexcept;

    ReadStatus read_batch(struct auto_imu_sample* buf,
                          std::size_t max_samples,
                          std::size_t* out_count,
                          int* err_out = nullptr) const noexcept;

    bool get_config(struct auto_imu_config& cfg, int* err_out = nullptr) const noexcept;
    bool set_config(const struct auto_imu_config& cfg, int* err_out = nullptr) const noexcept;
    bool get_client_stats(struct auto_imu_client_stats& stats, int* err_out = nullptr) const noexcept;
    bool flush(int* err_out = nullptr) const noexcept;
    bool inject_fault(uint32_t fault_mask, int* err_out = nullptr) const noexcept;
    bool reset_stats(int* err_out = nullptr) const noexcept;

   private:
    int dev_fd_ = -1;
    int epoll_fd_ = -1;
};

}  // namespace auto_imu
