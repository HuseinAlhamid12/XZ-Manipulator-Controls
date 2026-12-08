#ifndef AS5600_OBSERVER_H
#define AS5600_OBSERVER_H

#include "as5600.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Discrete-time 2nd-order critically damped PLL / alpha-beta velocity observer
 * for 12-bit AS5600 rotary encoders (4096 counts/rev).
 *
 * Uses exact z-domain double-pole placement:
 *   p = exp(-omega_n * dt),  alpha = 1 - p^2,  beta = (1 - p)^2
 * which is unconditionally stable with zero Nyquist ringing for all
 * bandwidths and sample rates, and caches (alpha, beta/dt) when dt is steady.
 *
 * Multi-turn position is split into exact integer revolutions (`turns`) plus a
 * bounded single-turn fractional angle (`pos_frac` in [0, 4096)) to avoid
 * IEEE-754 float32 precision loss over long runs.
 */
#define AS5600_OBSERVER_DEFAULT_BW_HZ  (20.0f)
#define AS5600_OBSERVER_MIN_BW_HZ      (0.5f)
#define AS5600_OBSERVER_MAX_BW_HZ      (250.0f)
#define AS5600_OBSERVER_MIN_DT_S       (1.0e-5f)
#define AS5600_OBSERVER_MAX_DT_S       (0.25f)

typedef struct
{
    int32_t turns;
    float pos_frac;        /* Estimated single-turn counts in [0, 4096) */
    float vel_cps;         /* Estimated angular velocity (counts / s) */
    float omega_n_rad_s;   /* Natural frequency 2*pi*f_bw (rad / s) */
    float cached_dt_s;     /* Last dt used to compute alpha / beta_over_dt */
    float alpha;           /* Position innovation gain */
    float beta_over_dt;    /* Velocity innovation gain (beta / dt) */
    float last_err_cnt;    /* Last circular innovation (counts) */
    bool seeded;           /* True after first sample or explicit seed */
} as5600_observer_t;

/* Initialize observer with natural bandwidth f_bw_hz and nominal sample period nominal_dt_s. */
as5600_result_t as5600_observer_init(
    as5600_observer_t *obs,
    float bandwidth_hz,
    float nominal_dt_s);

/* Update bandwidth at runtime without resetting tracked position/velocity. */
as5600_result_t as5600_observer_set_bandwidth(
    as5600_observer_t *obs,
    float bandwidth_hz);

/* Reset observer to unseeded state (retaining configured bandwidth). */
void as5600_observer_reset(as5600_observer_t *obs);

/* Explicitly seed position (counts in 0..4095) and initial velocity (counts/s). */
void as5600_observer_seed(
    as5600_observer_t *obs,
    uint16_t raw_counts,
    int32_t initial_turns,
    float initial_vel_cps);

/*
 * Advance observer by one sample.
 *   raw_counts  - Current 12-bit encoder angle (0..4095, raw or LUT-corrected).
 *   dt_s        - Elapsed time since previous sample in seconds (> 0).
 *   accel_ff_cps2 - Commanded acceleration feedforward (counts/s^2), or 0.0f.
 */
as5600_result_t as5600_observer_update(
    as5600_observer_t *obs,
    uint16_t raw_counts,
    float dt_s,
    float accel_ff_cps2);

/* Exact unwrapped integer counts: turns * 4096 + round(pos_frac). */
int64_t as5600_observer_position_counts(const as5600_observer_t *obs);

/* Unwrapped position in degrees (double precision to preserve sub-LSB over many turns). */
double as5600_observer_position_deg(const as5600_observer_t *obs);

/* Estimated angular velocity in counts/s. */
float as5600_observer_velocity_cps(const as5600_observer_t *obs);

/* Estimated angular velocity in degrees/s. */
float as5600_observer_velocity_dps(const as5600_observer_t *obs);

/* Estimated angular velocity in revolutions/s. */
float as5600_observer_velocity_rps(const as5600_observer_t *obs);

#ifdef __cplusplus
}
#endif

#endif
