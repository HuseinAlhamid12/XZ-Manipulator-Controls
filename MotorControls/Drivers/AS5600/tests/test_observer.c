#include "as5600_observer.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static unsigned long checks = 0UL;

#define CHECK(expression)                                                               \
    do                                                                                  \
    {                                                                                   \
        ++checks;                                                                       \
        if (!(expression))                                                              \
        {                                                                               \
            (void)fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expression);      \
            exit(EXIT_FAILURE);                                                         \
        }                                                                               \
    } while (0)

static void test_init_and_validation(void)
{
    as5600_observer_t obs;

    CHECK(as5600_observer_init(NULL, 20.0f, 0.001f) == AS5600_ERROR_ARGUMENT);
    CHECK(as5600_observer_init(&obs, 0.0f, 0.001f) == AS5600_ERROR_ARGUMENT);
    CHECK(as5600_observer_init(&obs, 500.0f, 0.001f) == AS5600_ERROR_ARGUMENT);
    CHECK(as5600_observer_init(&obs, 20.0f, 0.0f) == AS5600_ERROR_ARGUMENT);
    CHECK(as5600_observer_init(&obs, 20.0f, 1.0f) == AS5600_ERROR_ARGUMENT);

    CHECK(as5600_observer_init(&obs, 20.0f, 0.001f) == AS5600_OK);
    CHECK(!obs.seeded);
    CHECK(obs.alpha > 0.20f && obs.alpha < 0.25f);
    CHECK(as5600_observer_position_counts(&obs) == 0);
    CHECK(as5600_observer_velocity_cps(&obs) == 0.0f);

    /* Reject bad dt or non-finite accel_ff */
    CHECK(as5600_observer_update(&obs, 100U, 0.0f, 0.0f) == AS5600_ERROR_ARGUMENT);
    CHECK(as5600_observer_update(&obs, 100U, 0.001f, (float)NAN) == AS5600_ERROR_ARGUMENT);
}

static void test_constant_velocity_and_multiturn_wrap(void)
{
    as5600_observer_t obs;
    const float dt = 0.001f;       /* 1 kHz */
    const float true_rps = 2.5f;   /* 10240 counts/s */
    const float true_cps = true_rps * 4096.0f;
    double true_pos = 3900.0;      /* Start near 4096 boundary to force wrap immediately */
    int i = 0;

    CHECK(as5600_observer_init(&obs, 20.0f, dt) == AS5600_OK);

    /* Run 2.0 seconds = 5.0 full revolutions forward */
    for (i = 0; i <= 2000; ++i)
    {
        const uint16_t raw = (uint16_t)(((int64_t)llround(true_pos)) & 0x0FFFLL);
        CHECK(as5600_observer_update(&obs, raw, dt, 0.0f) == AS5600_OK);
        true_pos += (double)true_cps * (double)dt;
    }

    /* Steady-state constant-velocity error should be < 0.5% */
    CHECK(fabsf(as5600_observer_velocity_rps(&obs) - true_rps) < 0.01f);
    CHECK(obs.turns == 5 || obs.turns == 6);
    CHECK(obs.pos_frac >= 0.0f && obs.pos_frac < 4096.0f);

    /* Now reverse at -1.5 rev/s for 2.0 seconds (-3.0 revolutions) */
    for (i = 0; i < 2000; ++i)
    {
        true_pos -= 1.5 * 4096.0 * (double)dt;
        const int64_t wrapped = ((int64_t)llround(true_pos) % 4096LL + 4096LL) % 4096LL;
        CHECK(as5600_observer_update(&obs, (uint16_t)wrapped, dt, 0.0f) == AS5600_OK);
    }

    CHECK(fabsf(as5600_observer_velocity_rps(&obs) - (-1.5f)) < 0.01f);
    CHECK(llabs(as5600_observer_position_counts(&obs) - (int64_t)llround(true_pos)) <= 2LL);
}

static void test_accel_feedforward_zero_ramp_lag(void)
{
    as5600_observer_t obs_no_ff;
    as5600_observer_t obs_with_ff;
    const float dt = 0.001f;
    const float accel_cps2 = 20000.0f; /* ~4.88 rev/s^2 ramp */
    double true_pos = 500.0;
    double true_vel = 0.0;
    int i = 0;

    CHECK(as5600_observer_init(&obs_no_ff, 20.0f, dt) == AS5600_OK);
    CHECK(as5600_observer_init(&obs_with_ff, 20.0f, dt) == AS5600_OK);
    as5600_observer_seed(&obs_no_ff, 500U, 0, 0.0f);
    as5600_observer_seed(&obs_with_ff, 500U, 0, 0.0f);

    for (i = 1; i <= 500; ++i)
    {
        true_pos += (true_vel * (double)dt) + (0.5 * (double)accel_cps2 * (double)dt * (double)dt);
        true_vel += (double)accel_cps2 * (double)dt;
        const uint16_t raw = (uint16_t)(((int64_t)llround(true_pos)) & 0x0FFFLL);
        CHECK(as5600_observer_update(&obs_no_ff, raw, dt, 0.0f) == AS5600_OK);
        CHECK(as5600_observer_update(&obs_with_ff, raw, dt, accel_cps2) == AS5600_OK);
    }

    /* Without FF: steady-state ramp lag ~ 2*a/omega_n ~ 318 cps.
     * With FF: velocity lag collapses to quantization floor (< 15 cps). */
    const float err_no_ff = fabsf(as5600_observer_velocity_cps(&obs_no_ff) - (float)true_vel);
    const float err_with_ff = fabsf(as5600_observer_velocity_cps(&obs_with_ff) - (float)true_vel);
    CHECK(err_no_ff > 200.0f);
    CHECK(err_with_ff < 15.0f);
}

static void test_quantization_noise_rejection_at_standstill(void)
{
    as5600_observer_t obs;
    const float dt = 0.001f; /* 1 kHz */
    double sum_sq_obs = 0.0;
    double sum_sq_fd = 0.0;
    uint16_t prev = 492U;
    int i = 0;

    CHECK(as5600_observer_init(&obs, 20.0f, dt) == AS5600_OK);
    as5600_observer_seed(&obs, 492U, 0, 0.0f);

    /* Simulate +/-1 LSB boundary toggle at 1 kHz (worst-case 1-LSB finite-diff spike = 87.9 deg/s) */
    for (i = 0; i < 2000; ++i)
    {
        const uint16_t raw = ((i % 7) == 0) ? 493U : 492U;
        const float fd_dps = ((float)((int32_t)raw - (int32_t)prev) / dt) * (360.0f / 4096.0f);
        prev = raw;
        CHECK(as5600_observer_update(&obs, raw, dt, 0.0f) == AS5600_OK);
        const float obs_dps = as5600_observer_velocity_dps(&obs);
        sum_sq_fd += (double)fd_dps * (double)fd_dps;
        sum_sq_obs += (double)obs_dps * (double)obs_dps;
    }

    const double rms_fd = sqrt(sum_sq_fd / 2000.0);
    const double rms_obs = sqrt(sum_sq_obs / 2000.0);
    /* Observer should suppress 1 kHz quantization velocity RMS by > 25x */
    CHECK(rms_fd > 30.0);
    CHECK(rms_obs < (rms_fd / 25.0));
}

static void test_high_bandwidth_stability_and_variable_dt(void)
{
    as5600_observer_t obs;
    int i = 0;

    /* f_bw = 60 Hz at 500 Hz exceeds Euler stability bound (39.8 Hz),
     * but exact z-domain pole placement must stay strictly stable. */
    CHECK(as5600_observer_init(&obs, 60.0f, 0.002f) == AS5600_OK);
    as5600_observer_seed(&obs, 1000U, 0, 0.0f);

    for (i = 0; i < 200; ++i)
    {
        const float dt = ((i % 3) == 0) ? 0.0024f : 0.0018f;
        CHECK(as5600_observer_update(&obs, 1050U, dt, 0.0f) == AS5600_OK);
        CHECK(isfinite(obs.pos_frac) && isfinite(obs.vel_cps));
    }

    CHECK(fabsf(obs.pos_frac - 1050.0f) < 0.05f);
    CHECK(fabsf(obs.vel_cps) < 1.0f);
}

int main(void)
{
    test_init_and_validation();
    test_constant_velocity_and_multiturn_wrap();
    test_accel_feedforward_zero_ramp_lag();
    test_quantization_noise_rejection_at_standstill();
    test_high_bandwidth_stability_and_variable_dt();
    (void)printf("observer: %lu checks passed\n", checks);
    return EXIT_SUCCESS;
}
