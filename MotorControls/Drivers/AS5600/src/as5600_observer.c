#include "as5600_observer.h"

#include <math.h>
#include <string.h>

#define AS5600_OBS_COUNTS_PER_REV      (4096.0f)
#define AS5600_OBS_INV_COUNTS_PER_REV  (1.0f / 4096.0f)
#define AS5600_OBS_HALF_REV            (2048.0f)
#define AS5600_OBS_DEG_PER_COUNT       (360.0f / 4096.0f)
#define AS5600_OBS_TWO_PI              (6.28318530717958647692f)
#define AS5600_OBS_DT_REL_TOL          (1.0e-3f)

/*
 * Wrap into [-2048, +2048). The innovation of a seeded observer is normally
 * already in range, and crosses it at most once per revolution, so the
 * common path is two compares. A single +/-4096 step is exact (Sterbenz) for
 * |diff| <= 8192; larger steps fall back to floorf, whose quotient rounding
 * can land one revolution off and is corrected by the trailing step.
 */
static float wrap_pm_half_rev(float diff)
{
    float w = diff;

    if ((w >= -AS5600_OBS_HALF_REV) && (w < AS5600_OBS_HALF_REV))
    {
        return w;
    }
    if ((w < -(AS5600_OBS_HALF_REV + AS5600_OBS_COUNTS_PER_REV)) ||
        (w >= (AS5600_OBS_HALF_REV + AS5600_OBS_COUNTS_PER_REV)))
    {
        w -= floorf((w + AS5600_OBS_HALF_REV) * AS5600_OBS_INV_COUNTS_PER_REV) *
             AS5600_OBS_COUNTS_PER_REV;
    }
    if (w >= AS5600_OBS_HALF_REV)
    {
        w -= AS5600_OBS_COUNTS_PER_REV;
    }
    else if (w < -AS5600_OBS_HALF_REV)
    {
        w += AS5600_OBS_COUNTS_PER_REV;
    }
    return w;
}

static void update_gains_for_dt(as5600_observer_t *obs, float dt_s)
{
    const float p = expf(-(obs->omega_n_rad_s * dt_s));
    const float one_minus_p = 1.0f - p;

    obs->alpha = 1.0f - (p * p);
    obs->beta_over_dt = (one_minus_p * one_minus_p) / dt_s;
    obs->cached_dt_s = dt_s;
}

static bool is_valid_bandwidth(float bandwidth_hz)
{
    return isfinite(bandwidth_hz) &&
           (bandwidth_hz >= AS5600_OBSERVER_MIN_BW_HZ) &&
           (bandwidth_hz <= AS5600_OBSERVER_MAX_BW_HZ);
}

static bool is_valid_dt(float dt_s)
{
    return isfinite(dt_s) &&
           (dt_s >= AS5600_OBSERVER_MIN_DT_S) &&
           (dt_s <= AS5600_OBSERVER_MAX_DT_S);
}

as5600_result_t as5600_observer_init(
    as5600_observer_t *obs,
    float bandwidth_hz,
    float nominal_dt_s)
{
    if ((obs == NULL) || !is_valid_bandwidth(bandwidth_hz) || !is_valid_dt(nominal_dt_s))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    (void)memset(obs, 0, sizeof(*obs));
    obs->omega_n_rad_s = AS5600_OBS_TWO_PI * bandwidth_hz;
    update_gains_for_dt(obs, nominal_dt_s);
    return AS5600_OK;
}

as5600_result_t as5600_observer_set_bandwidth(
    as5600_observer_t *obs,
    float bandwidth_hz)
{
    if ((obs == NULL) || !is_valid_bandwidth(bandwidth_hz))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    obs->omega_n_rad_s = AS5600_OBS_TWO_PI * bandwidth_hz;
    if (is_valid_dt(obs->cached_dt_s))
    {
        update_gains_for_dt(obs, obs->cached_dt_s);
    }
    return AS5600_OK;
}

void as5600_observer_reset(as5600_observer_t *obs)
{
    if (obs != NULL)
    {
        obs->turns = 0;
        obs->pos_frac = 0.0f;
        obs->vel_cps = 0.0f;
        obs->last_err_cnt = 0.0f;
        obs->seeded = false;
    }
}

void as5600_observer_seed(
    as5600_observer_t *obs,
    uint16_t raw_counts,
    int32_t initial_turns,
    float initial_vel_cps)
{
    if (obs != NULL)
    {
        obs->turns = initial_turns;
        obs->pos_frac = (float)(raw_counts & AS5600_ANGLE_MAX);
        obs->vel_cps = isfinite(initial_vel_cps) ? initial_vel_cps : 0.0f;
        obs->last_err_cnt = 0.0f;
        obs->seeded = true;
    }
}

as5600_result_t as5600_observer_update(
    as5600_observer_t *obs,
    uint16_t raw_counts,
    float dt_s,
    float accel_ff_cps2)
{
    const uint16_t meas_u16 = (uint16_t)(raw_counts & AS5600_ANGLE_MAX);
    float accel_dt = 0.0f;
    float pos_pred = 0.0f;
    float vel_pred = 0.0f;
    float err = 0.0f;
    float pos_new = 0.0f;

    if ((obs == NULL) || !is_valid_dt(dt_s) || !isfinite(accel_ff_cps2) ||
        (obs->omega_n_rad_s <= 0.0f))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    if (fabsf(dt_s - obs->cached_dt_s) > (AS5600_OBS_DT_REL_TOL * obs->cached_dt_s))
    {
        update_gains_for_dt(obs, dt_s);
    }

    if (!obs->seeded)
    {
        as5600_observer_seed(obs, meas_u16, 0, 0.0f);
        return AS5600_OK;
    }

    /* 1. Kinematic predict with optional commanded acceleration feedforward:
     *    p + v*dt + a*dt^2/2 == p + (v + a*dt/2)*dt  (FMA-friendly, and
     *    identical to p + v*dt when a == 0). */
    accel_dt = accel_ff_cps2 * dt_s;
    pos_pred = obs->pos_frac + ((obs->vel_cps + (0.5f * accel_dt)) * dt_s);
    vel_pred = obs->vel_cps + accel_dt;

    /* 2. Wrap-invariant circular innovation on the 12-bit ring */
    err = wrap_pm_half_rev((float)meas_u16 - pos_pred);

    /* 3. Critically damped alpha-beta correction */
    pos_new = pos_pred + (obs->alpha * err);
    obs->vel_cps = vel_pred + (obs->beta_over_dt * err);
    obs->last_err_cnt = err;

    /* 4. Normalize pos_frac into [0, 4096) and carry exact revolutions into
     *    int32_t. Out of range only on a revolution crossing. Subtracting
     *    carry*4096 is exact except for a tiny negative pos_new, whose sum
     *    with 4096 can round up to exactly 4096.0f: fold that into a carry. */
    if ((pos_new < 0.0f) || (pos_new >= AS5600_OBS_COUNTS_PER_REV))
    {
        float carry = floorf(pos_new * AS5600_OBS_INV_COUNTS_PER_REV);

        pos_new -= carry * AS5600_OBS_COUNTS_PER_REV;
        if (pos_new >= AS5600_OBS_COUNTS_PER_REV)
        {
            pos_new = 0.0f;
            carry += 1.0f;
        }
        obs->turns += (int32_t)carry;
    }
    obs->pos_frac = pos_new;

    return AS5600_OK;
}

int64_t as5600_observer_position_counts(const as5600_observer_t *obs)
{
    if ((obs == NULL) || !obs->seeded)
    {
        return 0;
    }
    return ((int64_t)obs->turns * INT64_C(4096)) + (int64_t)lrintf(obs->pos_frac);
}

double as5600_observer_position_deg(const as5600_observer_t *obs)
{
    if ((obs == NULL) || !obs->seeded)
    {
        return 0.0;
    }
    return (((double)obs->turns * 4096.0) + (double)obs->pos_frac) * (360.0 / 4096.0);
}

float as5600_observer_velocity_cps(const as5600_observer_t *obs)
{
    if ((obs == NULL) || !obs->seeded)
    {
        return 0.0f;
    }
    return obs->vel_cps;
}

float as5600_observer_velocity_dps(const as5600_observer_t *obs)
{
    return as5600_observer_velocity_cps(obs) * AS5600_OBS_DEG_PER_COUNT;
}

float as5600_observer_velocity_rps(const as5600_observer_t *obs)
{
    return as5600_observer_velocity_cps(obs) * AS5600_OBS_INV_COUNTS_PER_REV;
}
