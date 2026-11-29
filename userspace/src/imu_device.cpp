// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/imu_device.hpp"

#include <cerrno>
#include <fcntl.h>
#include <sys/epoll.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace auto_imu {

ImuDevice::~ImuDevice() {
    close();
}

ImuDevice::ImuDevice(ImuDevice&& other) noexcept
    : dev_fd_(other.dev_fd_), epoll_fd_(other.epoll_fd_) {
    other.dev_fd_ = -1;
    other.epoll_fd_ = -1;
}

ImuDevice& ImuDevice::operator=(ImuDevice&& other) noexcept {
    if (this != &other) {
        close();
        dev_fd_ = other.dev_fd_;
        epoll_fd_ = other.epoll_fd_;
        other.dev_fd_ = -1;
        other.epoll_fd_ = -1;
    }
    return *this;
}

bool ImuDevice::open(const std::string& path, bool nonblock, int* err_out) {
    close();

    int flags = O_RDONLY | O_CLOEXEC;
    if (nonblock) {
        flags |= O_NONBLOCK;
    }

    const int fd = ::open(path.c_str(), flags);
    if (fd < 0) {
        if (err_out != nullptr) {
            *err_out = errno;
        }
        return false;
    }

    const int epfd = ::epoll_create1(EPOLL_CLOEXEC);
    if (epfd < 0) {
        const int saved_err = errno;
        ::close(fd);
        if (err_out != nullptr) {
            *err_out = saved_err;
        }
        return false;
    }

    struct epoll_event ev{};
    ev.events = EPOLLIN | EPOLLRDNORM;
    ev.data.fd = fd;
    if (::epoll_ctl(epfd, EPOLL_CTL_ADD, fd, &ev) != 0) {
        const int saved_err = errno;
        ::close(epfd);
        ::close(fd);
        if (err_out != nullptr) {
            *err_out = saved_err;
        }
        return false;
    }

    dev_fd_ = fd;
    epoll_fd_ = epfd;
    return true;
}

void ImuDevice::close() noexcept {
    if (epoll_fd_ >= 0) {
        ::close(epoll_fd_);
        epoll_fd_ = -1;
    }
    if (dev_fd_ >= 0) {
        ::close(dev_fd_);
        dev_fd_ = -1;
    }
}

WaitStatus ImuDevice::wait_readable(int timeout_ms,
                                    uint32_t* events_out,
                                    int* err_out) const noexcept {
    if (epoll_fd_ < 0) {
        if (err_out != nullptr) {
            *err_out = EBADF;
        }
        return WaitStatus::kError;
    }

    struct epoll_event ev{};
    const int rc = ::epoll_wait(epoll_fd_, &ev, 1, timeout_ms);
    if (rc == 0) {
        if (events_out != nullptr) {
            *events_out = 0U;
        }
        return WaitStatus::kTimeout;
    }
    if (rc < 0) {
        const int err = errno;
        if (err_out != nullptr) {
            *err_out = err;
        }
        if (err == EINTR) {
            return WaitStatus::kInterrupted;
        }
        return WaitStatus::kError;
    }

    if (events_out != nullptr) {
        *events_out = ev.events;
    }
    if ((ev.events & (EPOLLIN | EPOLLRDNORM)) != 0U) {
        return WaitStatus::kReady;
    }
    if ((ev.events & (EPOLLHUP | EPOLLERR)) != 0U) {
        return WaitStatus::kHangup;
    }
    return WaitStatus::kReady;
}

ReadStatus ImuDevice::read_batch(struct auto_imu_sample* buf,
                                 std::size_t max_samples,
                                 std::size_t* out_count,
                                 int* err_out) const noexcept {
    if (out_count != nullptr) {
        *out_count = 0U;
    }
    if (dev_fd_ < 0 || buf == nullptr || max_samples == 0U) {
        if (err_out != nullptr) {
            *err_out = EINVAL;
        }
        return ReadStatus::kError;
    }

    const ssize_t n = ::read(dev_fd_, buf, max_samples * sizeof(struct auto_imu_sample));
    if (n > 0) {
        if (out_count != nullptr) {
            *out_count = static_cast<std::size_t>(n) / sizeof(struct auto_imu_sample);
        }
        return ReadStatus::kOk;
    }
    if (n == 0) {
        if (err_out != nullptr) {
            *err_out = ENODEV;
        }
        return ReadStatus::kDeviceRemoved;
    }

    const int err = errno;
    if (err_out != nullptr) {
        *err_out = err;
    }
    if (err == EAGAIN || err == EWOULDBLOCK) {
        return ReadStatus::kWouldBlock;
    }
    if (err == ENODEV) {
        return ReadStatus::kDeviceRemoved;
    }
    if (err == EINTR) {
        return ReadStatus::kInterrupted;
    }
    return ReadStatus::kError;
}

bool ImuDevice::get_config(struct auto_imu_config& cfg, int* err_out) const noexcept {
    if (dev_fd_ < 0) {
        if (err_out != nullptr) {
            *err_out = EBADF;
        }
        return false;
    }
    if (::ioctl(dev_fd_, AUTO_IMU_IOC_GET_CONFIG, &cfg) != 0) {
        if (err_out != nullptr) {
            *err_out = errno;
        }
        return false;
    }
    return true;
}

bool ImuDevice::set_config(const struct auto_imu_config& cfg, int* err_out) const noexcept {
    if (dev_fd_ < 0) {
        if (err_out != nullptr) {
            *err_out = EBADF;
        }
        return false;
    }
    if (::ioctl(dev_fd_, AUTO_IMU_IOC_SET_CONFIG, &cfg) != 0) {
        if (err_out != nullptr) {
            *err_out = errno;
        }
        return false;
    }
    return true;
}

bool ImuDevice::get_client_stats(struct auto_imu_client_stats& stats,
                                 int* err_out) const noexcept {
    if (dev_fd_ < 0) {
        if (err_out != nullptr) {
            *err_out = EBADF;
        }
        return false;
    }
    if (::ioctl(dev_fd_, AUTO_IMU_IOC_GET_CLIENT_STATS, &stats) != 0) {
        if (err_out != nullptr) {
            *err_out = errno;
        }
        return false;
    }
    return true;
}

bool ImuDevice::flush(int* err_out) const noexcept {
    if (dev_fd_ < 0) {
        if (err_out != nullptr) {
            *err_out = EBADF;
        }
        return false;
    }
    if (::ioctl(dev_fd_, AUTO_IMU_IOC_FLUSH) != 0) {
        if (err_out != nullptr) {
            *err_out = errno;
        }
        return false;
    }
    return true;
}

bool ImuDevice::inject_fault(uint32_t fault_mask, int* err_out) const noexcept {
    if (dev_fd_ < 0) {
        if (err_out != nullptr) {
            *err_out = EBADF;
        }
        return false;
    }
    __u32 mask = fault_mask;
    if (::ioctl(dev_fd_, AUTO_IMU_IOC_INJECT_FAULT, &mask) != 0) {
        if (err_out != nullptr) {
            *err_out = errno;
        }
        return false;
    }
    return true;
}

bool ImuDevice::reset_stats(int* err_out) const noexcept {
    if (dev_fd_ < 0) {
        if (err_out != nullptr) {
            *err_out = EBADF;
        }
        return false;
    }
    if (::ioctl(dev_fd_, AUTO_IMU_IOC_RESET_STATS) != 0) {
        if (err_out != nullptr) {
            *err_out = errno;
        }
        return false;
    }
    return true;
}

}  // namespace auto_imu
