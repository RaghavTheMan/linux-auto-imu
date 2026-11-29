/* SPDX-License-Identifier: GPL-2.0 */
/*
 * linux-auto-imu — Pure-Integer Q15 + xorshift32 Waveform & Fault Synthesizer
 *
 * No floating-point types or FPU instructions are permitted in kernel space.
 */

#ifndef _AUTO_IMU_SYNTH_H
#define _AUTO_IMU_SYNTH_H

#include <linux/types.h>
#include <uapi/auto_imu.h>

struct auto_imu_synth_state {
	u32 phase_slow;
	u32 phase_fast;
	u32 prng_state;
	bool stuck_latched;
	s16 stuck_accel[3];
	s16 stuck_gyro[3];
};

void auto_imu_synth_init(struct auto_imu_synth_state *st, u32 seed);
void auto_imu_synth_next(struct auto_imu_synth_state *st,
			 const struct auto_imu_config *cfg,
			 struct auto_imu_sample *out);

#endif /* _AUTO_IMU_SYNTH_H */
