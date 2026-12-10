#include "test_util.h"

#include "xz_kinematics.h"

static xz_config_t bin_cfg(void)
{
    xz_config_t cfg;
    XZ_CHECK_EQ(xz_config_set_defaults(&cfg), XZ_OK);
    cfg.place_pass_x_01mm = 1500;
    cfg.place_reject_x_01mm = 2000;
    return cfg;
}

static void test_x_and_z_scaling(void)
{
    int32_t steps = 0;
    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(0, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 0);
    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(1, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 64);
    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(2240, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 143360);
    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(-5, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, -320);

    XZ_CHECK_EQ(xz_kin_z_01mm_to_steps(1, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 320);
    XZ_CHECK_EQ(xz_kin_z_01mm_to_steps(936, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 299520);
    XZ_CHECK_EQ(xz_kin_z_01mm_to_steps(-2, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, -640);
}

static void test_scaling_overflow_and_null(void)
{
    const int32_t sentinel = 0x5A5A5A5A;
    int32_t steps = sentinel;
    /* 33554431 * 64 = INT32_MAX - 63: last representable X; one more overflows. */
    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(33554431, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 2147483584);
    steps = sentinel;
    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(33554432, &steps), XZ_ERR_OVERFLOW);
    XZ_CHECK_EQ(steps, sentinel);
    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(INT32_MIN, &steps), XZ_ERR_OVERFLOW);
    XZ_CHECK_EQ(steps, sentinel);

    XZ_CHECK_EQ(xz_kin_z_01mm_to_steps(6710886, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 2147483520);
    steps = sentinel;
    XZ_CHECK_EQ(xz_kin_z_01mm_to_steps(6710887, &steps), XZ_ERR_OVERFLOW);
    XZ_CHECK_EQ(steps, sentinel);
    XZ_CHECK_EQ(xz_kin_z_01mm_to_steps(INT32_MAX, &steps), XZ_ERR_OVERFLOW);
    XZ_CHECK_EQ(steps, sentinel);

    XZ_CHECK_EQ(xz_kin_x_01mm_to_steps(1, NULL), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_kin_z_01mm_to_steps(1, NULL), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(1, NULL), XZ_ERR_NULL);
}

static void test_r_fold_known_values(void)
{
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(0), 0);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(1800), 1800);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(-1800), -1800);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(1801), -1799);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(-1801), 1799);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(3600), 0);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(-3600), 0);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(3601), 1);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(5400), 1800);
    XZ_CHECK_EQ(xz_kin_r_fold_01deg(-5400), 1800); /* folds into (-1800, 1800] */
}

static void test_r_fold_properties(void)
{
    static const int32_t extremes[] = {INT32_MAX, INT32_MIN, INT32_MAX - 1, INT32_MIN + 1};
    for (int32_t a = -20000; a <= 20000; ++a) {
        const int32_t f = xz_kin_r_fold_01deg(a);
        const int64_t diff = (int64_t)a - (int64_t)f;
        XZ_CHECK(f >= -1800 && f <= 1800);
        XZ_CHECK(diff % 3600 == 0); /* same physical angle */
        if (a >= -1800 && a <= 1800) {
            XZ_CHECK_EQ(f, a); /* in-range values untouched */
        } else {
            XZ_CHECK(f > -1800);
        }
    }
    for (size_t i = 0U; i < sizeof(extremes) / sizeof(extremes[0]); ++i) {
        const int32_t f = xz_kin_r_fold_01deg(extremes[i]);
        XZ_CHECK(f > -1800 && f <= 1800);
        XZ_CHECK(((int64_t)extremes[i] - (int64_t)f) % 3600 == 0);
    }
}

static void test_r_steps_known_values(void)
{
    int32_t steps = 0;
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(1800, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 12800);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(-1800, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, -12800);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(1801, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, -12793);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(3601, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 7);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(900, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 6400);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(0, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 0);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(1, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 7);
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(5, &steps), XZ_OK);
    XZ_CHECK_EQ(steps, 36); /* 35.56 rounds up */
    XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(INT32_MAX, &steps), XZ_OK); /* folded first: no overflow */
    XZ_CHECK(steps >= -12800 && steps <= 12800);
}

static void test_r_steps_rounding_property(void)
{
    for (int32_t corr = -1800; corr <= 1800; ++corr) {
        int32_t steps = 0;
        int32_t neg = 0;
        XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(corr, &steps), XZ_OK);
        XZ_CHECK_EQ(xz_kin_r_01deg_to_steps(-corr, &neg), XZ_OK);
        if (corr != 1800 && corr != -1800) {
            XZ_CHECK_EQ(neg, -steps); /* sign symmetric */
        }
        /* Nearest integer to corr*64/9: error below half a step (4.5/9). */
        const int32_t err = (steps * 9) - (corr * 64);
        XZ_CHECK(err >= -4 && err <= 4);
    }
}

static void test_soft_limits_are_inclusive(void)
{
    xz_config_t cfg = bin_cfg();
    XZ_CHECK(xz_kin_x_within_limits(&cfg, cfg.x_min_01mm));
    XZ_CHECK(xz_kin_x_within_limits(&cfg, cfg.x_max_01mm));
    XZ_CHECK(!xz_kin_x_within_limits(&cfg, cfg.x_min_01mm - 1));
    XZ_CHECK(!xz_kin_x_within_limits(&cfg, cfg.x_max_01mm + 1));
    XZ_CHECK(xz_kin_z_within_limits(&cfg, cfg.z_min_01mm));
    XZ_CHECK(xz_kin_z_within_limits(&cfg, cfg.z_max_01mm));
    XZ_CHECK(!xz_kin_z_within_limits(&cfg, cfg.z_min_01mm - 1));
    XZ_CHECK(!xz_kin_z_within_limits(&cfg, cfg.z_max_01mm + 1));
    XZ_CHECK(!xz_kin_x_within_limits(NULL, 500));
    XZ_CHECK(!xz_kin_z_within_limits(NULL, 500));
}

static void test_bin_selection(void)
{
    const xz_config_t cfg = bin_cfg();
    int32_t x = -1;
    bool rotate = true;

    /* Wire contract (communication_protocol.md): 0 non-elco, 1 elco benar, 2 elco terbalik. */
    XZ_CHECK_EQ(XZ_CLASS_NON_ELCO, 0);
    XZ_CHECK_EQ(XZ_CLASS_GOOD, 1);
    XZ_CHECK_EQ(XZ_CLASS_REVERSED, 2);
    XZ_CHECK_EQ(XZ_CLASS_MAX, 2);

    XZ_CHECK_EQ(xz_kin_select_bin(XZ_CLASS_GOOD, &cfg, &x, &rotate), XZ_OK);
    XZ_CHECK_EQ(x, 1500);
    XZ_CHECK(!rotate);

    XZ_CHECK_EQ(xz_kin_select_bin(XZ_CLASS_REVERSED, &cfg, &x, &rotate), XZ_OK);
    XZ_CHECK_EQ(x, 1500);
    XZ_CHECK(rotate);

    XZ_CHECK_EQ(xz_kin_select_bin(XZ_CLASS_NON_ELCO, &cfg, &x, &rotate), XZ_OK);
    XZ_CHECK_EQ(x, 2000);
    XZ_CHECK(!rotate);

    x = 77;
    rotate = true;
    XZ_CHECK_EQ(xz_kin_select_bin(3U, &cfg, &x, &rotate), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_kin_select_bin(255U, &cfg, &x, &rotate), XZ_ERR_RANGE);
    XZ_CHECK_EQ(x, 77); /* outputs untouched on failure */
    XZ_CHECK(rotate);

    XZ_CHECK_EQ(xz_kin_select_bin(0U, NULL, &x, &rotate), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_kin_select_bin(0U, &cfg, NULL, &rotate), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_kin_select_bin(0U, &cfg, &x, NULL), XZ_ERR_NULL);
}

int main(void)
{
    XZ_RUN(test_x_and_z_scaling);
    XZ_RUN(test_scaling_overflow_and_null);
    XZ_RUN(test_r_fold_known_values);
    XZ_RUN(test_r_fold_properties);
    XZ_RUN(test_r_steps_known_values);
    XZ_RUN(test_r_steps_rounding_property);
    XZ_RUN(test_soft_limits_are_inclusive);
    XZ_RUN(test_bin_selection);
    return xz_test_finish("xz_kinematics");
}
