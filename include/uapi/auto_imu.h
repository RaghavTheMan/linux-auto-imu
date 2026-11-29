/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * linux-auto-imu — Shared Kernel/Userspace UAPI Contract
 *
 * All structures are naturally aligned with zero implicit padding to prevent
 * ABI mismatch or uninitialized-padding leaks across copy_to_user().
 */

#ifndef _UAPI_LINUX_AUTO_IMU_H
#define _UAPI_LINUX_AUTO_IMU_H

#include <linux/ioctl.h>
#include <linux/types.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AUTO_IMU_DEVICE_NAME        "auto_imu"
#define AUTO_IMU_DEFAULT_DEV_PATH   "/dev/auto_imu"

/* Sampling & buffer limits */
#define AUTO_IMU_MIN_RATE_HZ        50U
#define AUTO_IMU_MAX_RATE_HZ        1000U
#define AUTO_IMU_DEFAULT_RATE_HZ    200U
#define AUTO_IMU_MAX_CLIENTS        16U
#define AUTO_IMU_CLIENT_FIFO_CAP    512U /* power-of-two sample capacity */
#define AUTO_IMU_MAX_NOISE_LEVEL    100U

/* Raw 16-bit signed ADC saturation rails */
#define AUTO_IMU_ADC_MAX            32767
#define AUTO_IMU_ADC_MIN            (-32767)

/* Full-scale accelerometer range indices */
enum auto_imu_accel_range {
	AUTO_IMU_ACCEL_RANGE_2G  = 0,
	AUTO_IMU_ACCEL_RANGE_4G  = 1,
	AUTO_IMU_ACCEL_RANGE_8G  = 2,
	AUTO_IMU_ACCEL_RANGE_16G = 3,
	AUTO_IMU_ACCEL_RANGE_MAX = 4
};

/* Full-scale gyroscope range indices */
enum auto_imu_gyro_range {
	AUTO_IMU_GYRO_RANGE_250DPS  = 0,
	AUTO_IMU_GYRO_RANGE_500DPS  = 1,
	AUTO_IMU_GYRO_RANGE_1000DPS = 2,
	AUTO_IMU_GYRO_RANGE_2000DPS = 3,
	AUTO_IMU_GYRO_RANGE_MAX     = 4
};

/* Deterministic synthetic vehicle motion profiles */
enum auto_imu_profile {
	AUTO_IMU_PROFILE_IDLE        = 0,
	AUTO_IMU_PROFILE_CONST_ACCEL = 1,
	AUTO_IMU_PROFILE_CORNERING   = 2,
	AUTO_IMU_PROFILE_VIBRATION   = 3,
	AUTO_IMU_PROFILE_HARD_BRAKE  = 4,
	AUTO_IMU_PROFILE_MAX         = 5
};

/* Fault injection bitmask (AUTO_IMU_IOC_INJECT_FAULT & config.fault_mask) */
#define AUTO_IMU_FAULT_NONE         0x00U
#define AUTO_IMU_FAULT_SATURATION   (1U << 0) /* Force rail saturation */
#define AUTO_IMU_FAULT_STUCK        (1U << 1) /* Freeze raw ADC counts */
#define AUTO_IMU_FAULT_HIGH_G       (1U << 2) /* Inject high-G impact spike */
#define AUTO_IMU_FAULT_VALID_MASK   (AUTO_IMU_FAULT_SATURATION | \
				     AUTO_IMU_FAULT_STUCK | \
				     AUTO_IMU_FAULT_HIGH_G)

/*
 * Sample flags bit layout (32-bit portable shift/mask encoding):
 *   [ 1: 0] accel_range_idx (0..3)
 *   [ 3: 2] gyro_range_idx  (0..3)
 *   [ 7: 4] profile_id      (0..4)
 *   [ 8]    AUTO_IMU_SFLAG_CLIPPED      (any axis clipped to ADC rail)
 *   [ 9]    AUTO_IMU_SFLAG_FAULT_SAT    (saturation fault active)
 *   [10]    AUTO_IMU_SFLAG_FAULT_STUCK  (stuck-sensor fault active)
 *   [11]    AUTO_IMU_SFLAG_FAULT_IMPACT (high-G impact fault active)
 *   [31:12] reserved (0)
 */
#define AUTO_IMU_FLAGS_ACCEL_SHIFT      0U
#define AUTO_IMU_FLAGS_ACCEL_MASK       0x03U
#define AUTO_IMU_FLAGS_GYRO_SHIFT       2U
#define AUTO_IMU_FLAGS_GYRO_MASK        0x03U
#define AUTO_IMU_FLAGS_PROFILE_SHIFT    4U
#define AUTO_IMU_FLAGS_PROFILE_MASK     0x0FU

#define AUTO_IMU_SFLAG_CLIPPED          (1U << 8)
#define AUTO_IMU_SFLAG_FAULT_SAT        (1U << 9)
#define AUTO_IMU_SFLAG_FAULT_STUCK      (1U << 10)
#define AUTO_IMU_SFLAG_FAULT_IMPACT     (1U << 11)
#define AUTO_IMU_SFLAG_MASK             (AUTO_IMU_SFLAG_CLIPPED | \
					 AUTO_IMU_SFLAG_FAULT_SAT | \
					 AUTO_IMU_SFLAG_FAULT_STUCK | \
					 AUTO_IMU_SFLAG_FAULT_IMPACT)

#define AUTO_IMU_PACK_FLAGS(ar, gr, prof, sflags) \
	((((__u32)(ar) & AUTO_IMU_FLAGS_ACCEL_MASK) << AUTO_IMU_FLAGS_ACCEL_SHIFT) | \
	 (((__u32)(gr) & AUTO_IMU_FLAGS_GYRO_MASK) << AUTO_IMU_FLAGS_GYRO_SHIFT) | \
	 (((__u32)(prof) & AUTO_IMU_FLAGS_PROFILE_MASK) << AUTO_IMU_FLAGS_PROFILE_SHIFT) | \
	 ((__u32)(sflags) & AUTO_IMU_SFLAG_MASK))

#define AUTO_IMU_GET_ACCEL_RANGE(f) \
	(((__u32)(f) >> AUTO_IMU_FLAGS_ACCEL_SHIFT) & AUTO_IMU_FLAGS_ACCEL_MASK)
#define AUTO_IMU_GET_GYRO_RANGE(f) \
	(((__u32)(f) >> AUTO_IMU_FLAGS_GYRO_SHIFT) & AUTO_IMU_FLAGS_GYRO_MASK)
#define AUTO_IMU_GET_PROFILE(f) \
	(((__u32)(f) >> AUTO_IMU_FLAGS_PROFILE_SHIFT) & AUTO_IMU_FLAGS_PROFILE_MASK)

/*
 * 32-byte naturally aligned IMU sample transferred via read(2).
 * Offsets: timestamp_ns=0, seq=8, accel=16, gyro=22, flags=28.
 */
struct auto_imu_sample {
	__u64 timestamp_ns; /* ktime_get_ns() monotonic kernel timestamp */
	__u64 seq;          /* Monotonic sample sequence counter (starts at 1) */
	__s16 accel[3];     /* Raw signed 16-bit ADC counts: X, Y, Z */
	__s16 gyro[3];      /* Raw signed 16-bit ADC counts: X, Y, Z */
	__u32 flags;        /* Self-describing range, profile & fault flags */
};

/*
 * 32-byte device configuration payload for GET_CONFIG / SET_CONFIG ioctls.
 */
struct auto_imu_config {
	__u32 rate_hz;
	__u32 accel_range_idx;
	__u32 gyro_range_idx;
	__u32 profile;
	__u32 fault_mask;
	__u32 noise_level;
	__u32 reserved[2];
};

/*
 * 32-byte per-client queue telemetry payload for GET_CLIENT_STATS ioctl.
 */
struct auto_imu_client_stats {
	__u64 enqueued;
	__u64 read_samples;
	__u64 overruns;
	__u32 fifo_used;
	__u32 fifo_cap;
};

#define AUTO_IMU_IOC_MAGIC             0xA1
#define AUTO_IMU_IOC_GET_CONFIG        _IOR(AUTO_IMU_IOC_MAGIC, 0x01, struct auto_imu_config)
#define AUTO_IMU_IOC_SET_CONFIG        _IOW(AUTO_IMU_IOC_MAGIC, 0x02, struct auto_imu_config)
#define AUTO_IMU_IOC_GET_CLIENT_STATS  _IOR(AUTO_IMU_IOC_MAGIC, 0x03, struct auto_imu_client_stats)
#define AUTO_IMU_IOC_FLUSH             _IO(AUTO_IMU_IOC_MAGIC,  0x04)
#define AUTO_IMU_IOC_INJECT_FAULT      _IOW(AUTO_IMU_IOC_MAGIC, 0x05, __u32)
#define AUTO_IMU_IOC_RESET_STATS       _IO(AUTO_IMU_IOC_MAGIC,  0x06)

#ifdef __cplusplus
}
#endif

#endif /* _UAPI_LINUX_AUTO_IMU_H */
