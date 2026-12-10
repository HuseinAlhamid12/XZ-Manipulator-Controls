#include "as5600_lut.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned long checks = 0UL;

#define CHECK(expression) do { \
    ++checks; \
    if (!(expression)) { \
        (void)fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expression); \
        exit(EXIT_FAILURE); \
    } \
} while (0)

#define TWO_PI 6.28318530717958647692

static double wrap_deg(double d)
{
    double w = fmod(d + 180.0, 360.0);
    if (w < 0.0)
    {
        w += 360.0;
    }
    return w - 180.0;
}

static uint16_t deg_to_raw(double deg)
{
    double w = fmod(deg, 360.0);
    if (w < 0.0)
    {
        w += 360.0;
    }
    return (uint16_t)((uint32_t)floor(((w * 4096.0) / 360.0) + 0.5) & 0x0FFFU);
}

static void test_identity_and_validation(void)
{
    as5600_lut_t lut;
    as5600_lut_reset(&lut);

    CHECK(!as5600_lut_is_valid(NULL));
    CHECK(!as5600_lut_is_valid(&lut));
    CHECK(as5600_lut_apply(NULL, 1234U) == 1234U);
    CHECK(as5600_lut_apply(&lut, 1234U) == 1234U);
    CHECK(as5600_lut_apply(&lut, 0xFFFFU) == 0x0FFFU);
    CHECK(as5600_lut_apply_q4(&lut, 100U) == (uint16_t)(100U << 4U));

    /* Argument validation */
    float refs[50] = {0};
    uint16_t cw[50] = {0};
    CHECK(as5600_lut_build_cw_ccw(NULL, refs, cw, NULL, 50U, 1, 4U, NULL) ==
          AS5600_ERROR_ARGUMENT);
    CHECK(as5600_lut_build_cw_ccw(&lut, refs, cw, NULL, 8U, 1, 4U, NULL) ==
          AS5600_ERROR_ARGUMENT);
    CHECK(as5600_lut_build_cw_ccw(&lut, refs, cw, NULL, 50U, 1, 0U, NULL) ==
          AS5600_ERROR_ARGUMENT);
    CHECK(as5600_lut_build_cw_ccw(&lut, refs, cw, NULL, 50U, 1, 9U, NULL) ==
          AS5600_ERROR_ARGUMENT);
    CHECK(as5600_lut_build_cw_ccw(&lut, refs, cw, NULL, 50U, 2, 4U, NULL) ==
          AS5600_ERROR_ARGUMENT);

    /* Out-of-range raw count rejected */
    cw[5] = 4096U;
    CHECK(as5600_lut_build_cw_ccw(&lut, refs, cw, NULL, 50U, 1, 4U, NULL) ==
          AS5600_ERROR_DATA);
}

static void test_stage3_like_harmonics_and_hysteresis(void)
{
    /*
     * Synthetic sweep mirroring Stage 3 X-axis harmonics:
     *   H1 = 0.29 deg, H2 = 0.41 deg, H4 = 0.40 deg (P2P ~ 1.8 deg)
     * plus +/-0.15 deg CW/CCW friction hysteresis and wrap-around at 0/4096.
     */
    enum { N_STOPS = 50 };
    float ref_deg[N_STOPS];
    uint16_t cw_raw[N_STOPS];
    uint16_t ccw_raw[N_STOPS];
    const double start_offset_deg = 340.0; /* crosses 360 -> 0 wrap cleanly */
    const double hyst_deg = 0.15;

    for (int i = 0; i < N_STOPS; ++i)
    {
        const double r = (360.0 * (double)i) / (double)N_STOPS;
        const double true_ang = fmod(start_offset_deg + r, 360.0);
        const double rad = (TWO_PI * true_ang) / 360.0;
        const double inl = (0.29 * cos(rad - 0.4)) +
                           (0.41 * sin((2.0 * rad) + 0.7)) +
                           (0.40 * cos((4.0 * rad) - 1.1));
        ref_deg[i] = (float)r;
        cw_raw[i] = deg_to_raw(true_ang + inl + hyst_deg);
        ccw_raw[i] = deg_to_raw(true_ang + inl - hyst_deg);
    }

    as5600_lut_t lut;
    as5600_lut_metrics_t metrics;
    CHECK(as5600_lut_build_cw_ccw(
              &lut, ref_deg, cw_raw, ccw_raw, N_STOPS, 0, 4U, &metrics) ==
          AS5600_OK);
    CHECK(as5600_lut_is_valid(&lut));
    CHECK(metrics.detected_sign == 1);
    CHECK(metrics.inl_before_p2p_deg > 1.5f);
    CHECK(metrics.inl_after_p2p_deg < 0.20f);
    CHECK(metrics.inl_after_rms_deg < 0.06f);
    CHECK(metrics.fwd_rev_hyst_rms_deg > 0.20f);

    /* Verify integer apply() across 360 deg reduces P2P error by >6x */
    double min_err = 1e9;
    double max_err = -1e9;
    for (int i = 0; i < N_STOPS; ++i)
    {
        const double r = (360.0 * (double)i) / (double)N_STOPS;
        const double true_ang = fmod(start_offset_deg + r, 360.0);
        const double rad = (TWO_PI * true_ang) / 360.0;
        const double inl = (0.29 * cos(rad - 0.4)) +
                           (0.41 * sin((2.0 * rad) + 0.7)) +
                           (0.40 * cos((4.0 * rad) - 1.1));
        const uint16_t raw = deg_to_raw(true_ang + inl);
        const uint16_t corr = as5600_lut_apply(&lut, raw);
        const double corr_deg = ((double)corr * 360.0) / 4096.0;
        const double e = wrap_deg(corr_deg - true_ang);
        if (e < min_err)
        {
            min_err = e;
        }
        if (e > max_err)
        {
            max_err = e;
        }
    }
    CHECK((max_err - min_err) < 0.25);

    /* CRC tamper detection */
    lut.offset_q4[128] = (int16_t)(lut.offset_q4[128] + 1);
    CHECK(!as5600_lut_is_valid(&lut));
}

static void test_negative_sign_autodetect(void)
{
    enum { N_STOPS = 64 };
    float ref_deg[N_STOPS];
    uint16_t cw_raw[N_STOPS];
    uint16_t ccw_raw[N_STOPS];

    for (int i = 0; i < N_STOPS; ++i)
    {
        const double r = (360.0 * (double)i) / (double)N_STOPS;
        const double true_ang = fmod(720.0 - r, 360.0);
        const double rad = (TWO_PI * true_ang) / 360.0;
        const double inl = (0.50 * sin(rad)) + (0.35 * cos(2.0 * rad));
        ref_deg[i] = (float)r;
        cw_raw[i] = deg_to_raw(true_ang + inl);
        ccw_raw[i] = deg_to_raw(true_ang + inl);
    }

    as5600_lut_t lut;
    as5600_lut_metrics_t metrics;
    CHECK(as5600_lut_build_cw_ccw(
              &lut, ref_deg, cw_raw, ccw_raw, N_STOPS, 0, 4U, &metrics) ==
          AS5600_OK);
    CHECK(metrics.detected_sign == -1);
    CHECK(metrics.inl_before_p2p_deg > 1.2f);
    CHECK(metrics.inl_after_p2p_deg < 0.20f);
}

int main(void)
{
    test_identity_and_validation();
    test_stage3_like_harmonics_and_hysteresis();
    test_negative_sign_autodetect();
    (void)printf("lut: %lu checks passed\n", checks);
    return EXIT_SUCCESS;
}
