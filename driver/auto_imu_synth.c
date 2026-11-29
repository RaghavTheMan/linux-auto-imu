// SPDX-License-Identifier: GPL-2.0
/*
 * linux-auto-imu — Pure-Integer Q15 + xorshift32 6-Axis IMU Synthesizer
 */

#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/string.h>

#include "auto_imu_synth.h"

#define AUTO_IMU_PRNG_DEFAULT_SEED	0x9E3779B9U
#define AUTO_IMU_SLOW_FREQ_MHZ		500ULL		/* 0.5 Hz */
#define AUTO_IMU_FAST_FREQ_MHZ		12000ULL	/* 12.0 Hz */

/*
 * 65-entry quarter-wave Q15 sine lookup table:
 * q15_sin_qtr[i] = round(32767 * sin(i * pi / 128)), i in [0, 64].
 */
static const s16 q15_sin_qtr[65] = {
	    0,   804,  1608,  2410,  3212,  4011,  4808,  5602,
	 6393,  7179,  7962,  8739,  9512, 10278, 11039, 11793,
	12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
	18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
	23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
	27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
	30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
	32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
	32767
};

static s16 auto_imu_sin_q15(u32 phase)
{
	u32 quad = phase >> 30;
	u32 rem = phase & 0x3FFFFFFFU;
	u32 idx;
	u32 frac;
	s32 y0;
	s32 y1;
	s32 val;

	if (quad & 1U) {
		if (rem == 0U) {
			val = q15_sin_qtr[64];
			return (quad >= 2U) ? (s16)(-val) : (s16)val;
		}
		rem = (1U << 30) - rem;
	}

	idx = rem >> 24;
	frac = (rem >> 16) & 0xFFU;
	y0 = q15_sin_qtr[idx];
	y1 = q15_sin_qtr[idx + 1U];
	val = y0 + (((y1 - y0) * (s32)frac) >> 8);

	return (quad >= 2U) ? (s16)(-val) : (s16)val;
}

static s16 auto_imu_cos_q15(u32 phase)
{
	return auto_imu_sin_q15(phase + (1U << 30));
}

static u32 auto_imu_xorshift32(u32 *state)
{
	u32 x = *state;

	if (unlikely(x == 0U))
		x = AUTO_IMU_PRNG_DEFAULT_SEED;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return x;
}

static s32 auto_imu_noise_sym(struct auto_imu_synth_state *st, u32 amplitude)
{
	u32 r;
	u32 span;

	if (amplitude == 0U)
		return 0;

	r = auto_imu_xorshift32(&st->prng_state);
	span = 2U * amplitude + 1U;
	return (s32)(r % span) - (s32)amplitude;
}

static s16 auto_imu_clamp_adc(s64 raw, u32 *sflags)
{
	if (raw > AUTO_IMU_ADC_MAX) {
		*sflags |= AUTO_IMU_SFLAG_CLIPPED;
		return AUTO_IMU_ADC_MAX;
	}
	if (raw < AUTO_IMU_ADC_MIN) {
		*sflags |= AUTO_IMU_SFLAG_CLIPPED;
		return AUTO_IMU_ADC_MIN;
	}
	return (s16)raw;
}

void auto_imu_synth_init(struct auto_imu_synth_state *st, u32 seed)
{
	memset(st, 0, sizeof(*st));
	st->prng_state = seed ? seed : AUTO_IMU_PRNG_DEFAULT_SEED;
}

void auto_imu_synth_next(struct auto_imu_synth_state *st,
			 const struct auto_imu_config *cfg,
			 struct auto_imu_sample *out)
{
	u32 rate_hz = cfg->rate_hz;
	u32 ar;
	u32 gr;
	u32 prof;
	u32 noise_lvl;
	u32 sflags = 0U;
	s32 accel_mg[3] = { 0, 0, 1000 };
	s32 gyro_mdps[3] = { 0, 0, 0 };
	s16 s;
	s16 c;
	s64 accel_lsb_per_g;
	s64 gyro_fs_dps;
	int i;

	if (unlikely(rate_hz < AUTO_IMU_MIN_RATE_HZ || rate_hz > AUTO_IMU_MAX_RATE_HZ))
		rate_hz = AUTO_IMU_DEFAULT_RATE_HZ;

	ar = (cfg->accel_range_idx < AUTO_IMU_ACCEL_RANGE_MAX) ?
	     cfg->accel_range_idx : AUTO_IMU_ACCEL_RANGE_4G;
	gr = (cfg->gyro_range_idx < AUTO_IMU_GYRO_RANGE_MAX) ?
	     cfg->gyro_range_idx : AUTO_IMU_GYRO_RANGE_500DPS;
	prof = (cfg->profile < AUTO_IMU_PROFILE_MAX) ?
	       cfg->profile : AUTO_IMU_PROFILE_IDLE;
	noise_lvl = (cfg->noise_level <= AUTO_IMU_MAX_NOISE_LEVEL) ?
		    cfg->noise_level : AUTO_IMU_MAX_NOISE_LEVEL;

	st->phase_slow += (u32)div_u64(AUTO_IMU_SLOW_FREQ_MHZ << 32,
				       (u64)rate_hz * 1000ULL);
	st->phase_fast += (u32)div_u64(AUTO_IMU_FAST_FREQ_MHZ << 32,
				       (u64)rate_hz * 1000ULL);

	s = auto_imu_sin_q15(st->phase_slow);
	c = auto_imu_cos_q15(st->phase_slow);

	switch (prof) {
	case AUTO_IMU_PROFILE_IDLE:
		accel_mg[0] = 0;
		accel_mg[1] = 0;
		accel_mg[2] = 1000;
		gyro_mdps[0] = 0;
		gyro_mdps[1] = 0;
		gyro_mdps[2] = 0;
		break;

	case AUTO_IMU_PROFILE_CONST_ACCEL:
		accel_mg[0] = 350 + (((s32)50 * s) >> 15);
		accel_mg[1] = 0;
		accel_mg[2] = 1000;
		gyro_mdps[0] = 0;
		gyro_mdps[1] = 0;
		gyro_mdps[2] = 0;
		break;

	case AUTO_IMU_PROFILE_CORNERING:
		accel_mg[0] = 50;
		accel_mg[1] = ((s32)600 * s) >> 15;
		accel_mg[2] = 980 + (((s32)20 * c) >> 15);
		gyro_mdps[0] = ((s32)12000 * c) >> 15;
		gyro_mdps[1] = 0;
		gyro_mdps[2] = ((s32)45000 * s) >> 15;
		break;

	case AUTO_IMU_PROFILE_VIBRATION: {
		s16 s1 = auto_imu_sin_q15(st->phase_fast);
		s16 s2 = auto_imu_sin_q15(st->phase_fast * 3U);
		s16 c1 = auto_imu_cos_q15(st->phase_fast);

		accel_mg[0] = ((s32)180 * s1 + (s32)70 * s2) >> 15;
		accel_mg[1] = ((s32)180 * c1 - (s32)70 * s2) >> 15;
		accel_mg[2] = 1000 + (((s32)350 * s1 + (s32)120 * s2) >> 15);
		gyro_mdps[0] = ((s32)8000 * s1) >> 15;
		gyro_mdps[1] = ((s32)8000 * c1) >> 15;
		gyro_mdps[2] = ((s32)5000 * s2) >> 15;
		break;
	}

	case AUTO_IMU_PROFILE_HARD_BRAKE:
		accel_mg[0] = -850 + (((s32)50 * s) >> 15);
		accel_mg[1] = 0;
		accel_mg[2] = 980;
		gyro_mdps[0] = 0;
		gyro_mdps[1] = -10000 + (((s32)5000 * c) >> 15);
		gyro_mdps[2] = 0;
		break;

	default:
		break;
	}

	if (noise_lvl > 0U) {
		u32 accel_amp = noise_lvl * 2U;
		u32 gyro_amp = noise_lvl * 50U;

		for (i = 0; i < 3; i++) {
			accel_mg[i] += auto_imu_noise_sym(st, accel_amp);
			gyro_mdps[i] += auto_imu_noise_sym(st, gyro_amp);
		}
	}

	if (cfg->fault_mask & AUTO_IMU_FAULT_HIGH_G) {
		accel_mg[0] += 12000;
		accel_mg[1] -= 8000;
		accel_mg[2] += 4000;
		sflags |= AUTO_IMU_SFLAG_FAULT_IMPACT;
	}

	accel_lsb_per_g = (s64)(16384U >> ar);
	gyro_fs_dps = (s64)(250U << gr);

	for (i = 0; i < 3; i++) {
		s64 raw_a = div_s64((s64)accel_mg[i] * accel_lsb_per_g, 1000LL);
		s64 raw_g = div_s64((s64)gyro_mdps[i] * 32768LL,
				    gyro_fs_dps * 1000LL);

		out->accel[i] = auto_imu_clamp_adc(raw_a, &sflags);
		out->gyro[i] = auto_imu_clamp_adc(raw_g, &sflags);
	}

	if (cfg->fault_mask & AUTO_IMU_FAULT_SATURATION) {
		for (i = 0; i < 3; i++) {
			out->accel[i] = AUTO_IMU_ADC_MAX;
			out->gyro[i] = AUTO_IMU_ADC_MAX;
		}
		sflags |= AUTO_IMU_SFLAG_FAULT_SAT | AUTO_IMU_SFLAG_CLIPPED;
	}

	if (cfg->fault_mask & AUTO_IMU_FAULT_STUCK) {
		if (!st->stuck_latched) {
			for (i = 0; i < 3; i++) {
				st->stuck_accel[i] = out->accel[i];
				st->stuck_gyro[i] = out->gyro[i];
			}
			st->stuck_latched = true;
		} else {
			for (i = 0; i < 3; i++) {
				out->accel[i] = st->stuck_accel[i];
				out->gyro[i] = st->stuck_gyro[i];
			}
		}
		sflags |= AUTO_IMU_SFLAG_FAULT_STUCK;
	} else {
		st->stuck_latched = false;
	}

	out->flags = AUTO_IMU_PACK_FLAGS(ar, gr, prof, sflags);
}
