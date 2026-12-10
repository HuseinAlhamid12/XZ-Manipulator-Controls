#include "test_util.h"

#include "xz_config.h"

static xz_config_t defaults(void)
{
    xz_config_t cfg;
    XZ_CHECK_EQ(xz_config_set_defaults(&cfg), XZ_OK);
    return cfg;
}

/* Mutate a default configuration with `stmt` and require validation to refuse it. */
#define EXPECT_INVALID(stmt)                                                                 \
    do {                                                                                     \
        xz_config_t cfg_ = defaults();                                                       \
        stmt;                                                                                \
        XZ_CHECK_EQ(xz_config_validate(&cfg_), XZ_ERR_CONFIG);                               \
    } while (0)

#define EXPECT_VALID(stmt)                                                                   \
    do {                                                                                     \
        xz_config_t cfg_ = defaults();                                                       \
        stmt;                                                                                \
        XZ_CHECK_EQ(xz_config_validate(&cfg_), XZ_OK);                                       \
    } while (0)

static void test_defaults_are_inert(void)
{
    const xz_config_t cfg = defaults();
    XZ_CHECK(!cfg.bounds_confirmed);
    XZ_CHECK(cfg.dry_run);
    XZ_CHECK(cfg.require_plc_trigger);
    XZ_CHECK(cfg.config_id != 0U);
    XZ_CHECK_EQ(cfg.vacuum_max_on_ms, XZ_VACUUM_MAX_ON_MS);
    XZ_CHECK_EQ(cfg.plc_debounce_ms, 8);
    /* Inert pose: every working Z collapses to safe_z so nothing can descend. */
    XZ_CHECK_EQ(cfg.pick_depth_01mm, cfg.safe_z_01mm);
    XZ_CHECK_EQ(cfg.place_z_01mm, cfg.safe_z_01mm);
    XZ_CHECK_EQ(xz_config_validate(&cfg), XZ_OK);
}

static void test_null_arguments(void)
{
    xz_config_t cfg = defaults();
    XZ_CHECK_EQ(xz_config_set_defaults(NULL), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_config_validate(NULL), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_config_validate(&cfg), XZ_OK);
}

static void test_rejects_inverted_or_oversized_limits(void)
{
    EXPECT_INVALID(cfg_.x_min_01mm = 2000; cfg_.x_max_01mm = 1000);
    EXPECT_INVALID(cfg_.x_max_01mm = cfg_.x_min_01mm);
    EXPECT_INVALID(cfg_.z_min_01mm = 800; cfg_.z_max_01mm = 100);
    EXPECT_INVALID(cfg_.z_max_01mm = cfg_.z_min_01mm);
    EXPECT_INVALID(cfg_.x_max_01mm = XZ_X_HOME_SPAN_01MM + 1);
    EXPECT_INVALID(cfg_.x_min_01mm = -1);
    EXPECT_INVALID(cfg_.z_max_01mm = XZ_Z_HOME_SPAN_01MM + 1);
    EXPECT_INVALID(cfg_.z_min_01mm = -1);
    EXPECT_INVALID(cfg_.config_id = 0U);
}

static void test_rejects_unsafe_depths(void)
{
    /* Z grows downward: working depths must never be above safe_z. */
    EXPECT_INVALID(cfg_.safe_z_01mm = 200; cfg_.pick_depth_01mm = 100; cfg_.place_z_01mm = 300);
    EXPECT_INVALID(cfg_.safe_z_01mm = 200; cfg_.pick_depth_01mm = 300; cfg_.place_z_01mm = 100);
    EXPECT_INVALID(cfg_.pick_depth_01mm = cfg_.z_max_01mm + 1);
    EXPECT_INVALID(cfg_.place_z_01mm = cfg_.z_max_01mm + 1);
    EXPECT_INVALID(cfg_.safe_z_01mm = cfg_.z_min_01mm - 1);
    EXPECT_INVALID(cfg_.safe_z_01mm = cfg_.z_max_01mm + 1);
    EXPECT_INVALID(cfg_.place_pass_x_01mm = cfg_.x_max_01mm + 1);
    EXPECT_INVALID(cfg_.place_reject_x_01mm = cfg_.x_min_01mm - 1);
    EXPECT_INVALID(cfg_.standby_x_01mm = cfg_.x_max_01mm + 1);
    EXPECT_VALID(cfg_.safe_z_01mm = 200; cfg_.pick_depth_01mm = 400; cfg_.place_z_01mm = 200);
}

static void test_rejects_zero_and_excessive_timeouts(void)
{
    EXPECT_INVALID(cfg_.move_timeout_ms = 0U);
    EXPECT_INVALID(cfg_.home_timeout_ms = 0U);
    EXPECT_INVALID(cfg_.plc_trigger_timeout_ms = 0U);
    EXPECT_INVALID(cfg_.frame_interbyte_timeout_ms = 0U);
    EXPECT_INVALID(cfg_.vacuum_grip_dwell_ms = 0U);
    EXPECT_INVALID(cfg_.vacuum_release_dwell_ms = 0U);
    EXPECT_INVALID(cfg_.vacuum_max_on_ms = 0U);
    EXPECT_INVALID(cfg_.vacuum_max_on_ms = XZ_VACUUM_MAX_ON_MS + 1U);
    EXPECT_INVALID(cfg_.vacuum_grip_dwell_ms = cfg_.vacuum_max_on_ms);
    EXPECT_INVALID(cfg_.move_timeout_ms = XZ_TIMEOUT_MAX_MS + 1U);
    EXPECT_INVALID(cfg_.frame_interbyte_timeout_ms = XZ_FRAME_TIMEOUT_MAX_MS + 1U);
    EXPECT_INVALID(cfg_.dedupe_window_ms = XZ_DEDUPE_WINDOW_MAX_MS + 1U);
    EXPECT_INVALID(cfg_.plc_debounce_ms = XZ_PLC_DEBOUNCE_MIN_MS - 1U);
    EXPECT_INVALID(cfg_.plc_debounce_ms = XZ_PLC_DEBOUNCE_MAX_MS + 1U);
    EXPECT_INVALID(cfg_.plc_stuck_high_ms = cfg_.plc_debounce_ms);
    /* Boundary values that must remain legal. */
    EXPECT_VALID(cfg_.dedupe_window_ms = 0U);
    EXPECT_VALID(cfg_.vacuum_max_on_ms = 2U; cfg_.vacuum_grip_dwell_ms = 1U);
    EXPECT_VALID(cfg_.plc_debounce_ms = XZ_PLC_DEBOUNCE_MIN_MS);
    EXPECT_VALID(cfg_.plc_debounce_ms = XZ_PLC_DEBOUNCE_MAX_MS);
}

int main(void)
{
    XZ_RUN(test_defaults_are_inert);
    XZ_RUN(test_null_arguments);
    XZ_RUN(test_rejects_inverted_or_oversized_limits);
    XZ_RUN(test_rejects_unsafe_depths);
    XZ_RUN(test_rejects_zero_and_excessive_timeouts);
    return xz_test_finish("xz_config");
}
