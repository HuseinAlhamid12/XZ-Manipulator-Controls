#include "xz_config.h"

/* Resolve 0/1 build-time switches to bool constants in the preprocessor. */
#if XZ_DEFAULT_BOUNDS_CONFIRMED
#define XZ_CFG_BOUNDS_CONFIRMED true
#else
#define XZ_CFG_BOUNDS_CONFIRMED false
#endif
#if XZ_DEFAULT_DRY_RUN
#define XZ_CFG_DRY_RUN true
#else
#define XZ_CFG_DRY_RUN false
#endif
#if XZ_DEFAULT_REQUIRE_PLC_TRIGGER
#define XZ_CFG_REQUIRE_PLC_TRIGGER true
#else
#define XZ_CFG_REQUIRE_PLC_TRIGGER false
#endif

static bool in_range_i32(int32_t v, int32_t lo, int32_t hi)
{
    return (v >= lo) && (v <= hi);
}

static bool in_range_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
    return (v >= lo) && (v <= hi);
}

xz_err_t xz_config_set_defaults(xz_config_t *cfg)
{
    if (cfg == NULL) {
        return XZ_ERR_NULL;
    }
    *cfg = (xz_config_t){
        .config_id = (uint8_t)(XZ_DEFAULT_CONFIG_ID),
        .bounds_confirmed = XZ_CFG_BOUNDS_CONFIRMED,
        .dry_run = XZ_CFG_DRY_RUN,
        .require_plc_trigger = XZ_CFG_REQUIRE_PLC_TRIGGER,
        .x_min_01mm = (int32_t)(XZ_DEFAULT_X_MIN_01MM),
        .x_max_01mm = (int32_t)(XZ_DEFAULT_X_MAX_01MM),
        .z_min_01mm = (int32_t)(XZ_DEFAULT_Z_MIN_01MM),
        .z_max_01mm = (int32_t)(XZ_DEFAULT_Z_MAX_01MM),
        .safe_z_01mm = (int32_t)(XZ_DEFAULT_SAFE_Z_01MM),
        .pick_depth_01mm = (int32_t)(XZ_DEFAULT_PICK_DEPTH_01MM),
        .place_z_01mm = (int32_t)(XZ_DEFAULT_PLACE_Z_01MM),
        .place_pass_x_01mm = (int32_t)(XZ_DEFAULT_PLACE_PASS_X_01MM),
        .place_reject_x_01mm = (int32_t)(XZ_DEFAULT_PLACE_REJECT_X_01MM),
        .standby_x_01mm = (int32_t)(XZ_DEFAULT_STANDBY_X_01MM),
        .vacuum_grip_dwell_ms = (uint32_t)(XZ_DEFAULT_VACUUM_GRIP_DWELL_MS),
        .vacuum_release_dwell_ms = (uint32_t)(XZ_DEFAULT_VACUUM_RELEASE_DWELL_MS),
        .vacuum_max_on_ms = (uint32_t)(XZ_DEFAULT_VACUUM_MAX_ON_MS),
        .plc_debounce_ms = (uint32_t)(XZ_DEFAULT_PLC_DEBOUNCE_MS),
        .plc_trigger_timeout_ms = (uint32_t)(XZ_DEFAULT_PLC_TRIGGER_TIMEOUT_MS),
        .plc_stuck_high_ms = (uint32_t)(XZ_DEFAULT_PLC_STUCK_HIGH_MS),
        .frame_interbyte_timeout_ms = (uint32_t)(XZ_DEFAULT_FRAME_TIMEOUT_MS),
        .dedupe_window_ms = (uint32_t)(XZ_DEFAULT_DEDUPE_WINDOW_MS),
        .move_timeout_ms = (uint32_t)(XZ_DEFAULT_MOVE_TIMEOUT_MS),
        .home_timeout_ms = (uint32_t)(XZ_DEFAULT_HOME_TIMEOUT_MS),
    };
    return XZ_OK;
}

xz_err_t xz_config_validate(const xz_config_t *cfg)
{
    if (cfg == NULL) {
        return XZ_ERR_NULL;
    }
    const bool limits_ok = (cfg->config_id != 0U)
        && in_range_i32(cfg->x_min_01mm, 0, XZ_X_HOME_SPAN_01MM)
        && in_range_i32(cfg->x_max_01mm, 0, XZ_X_HOME_SPAN_01MM)
        && (cfg->x_min_01mm < cfg->x_max_01mm)
        && in_range_i32(cfg->z_min_01mm, 0, XZ_Z_HOME_SPAN_01MM)
        && in_range_i32(cfg->z_max_01mm, 0, XZ_Z_HOME_SPAN_01MM)
        && (cfg->z_min_01mm < cfg->z_max_01mm);
    if (!limits_ok) {
        return XZ_ERR_CONFIG;
    }
    /* Z grows downward: every working depth must be at or below safe_z. */
    const bool poses_ok =
        in_range_i32(cfg->safe_z_01mm, cfg->z_min_01mm, cfg->z_max_01mm)
        && in_range_i32(cfg->pick_depth_01mm, cfg->safe_z_01mm, cfg->z_max_01mm)
        && in_range_i32(cfg->place_z_01mm, cfg->safe_z_01mm, cfg->z_max_01mm)
        && in_range_i32(cfg->place_pass_x_01mm, cfg->x_min_01mm, cfg->x_max_01mm)
        && in_range_i32(cfg->place_reject_x_01mm, cfg->x_min_01mm, cfg->x_max_01mm)
        && in_range_i32(cfg->standby_x_01mm, cfg->x_min_01mm, cfg->x_max_01mm);
    if (!poses_ok) {
        return XZ_ERR_CONFIG;
    }
    const bool timing_ok =
        in_range_u32(cfg->vacuum_max_on_ms, 1U, XZ_VACUUM_MAX_ON_MS)
        && in_range_u32(cfg->vacuum_grip_dwell_ms, 1U, cfg->vacuum_max_on_ms - 1U)
        && in_range_u32(cfg->vacuum_release_dwell_ms, 1U, XZ_TIMEOUT_MAX_MS)
        && in_range_u32(cfg->plc_debounce_ms, XZ_PLC_DEBOUNCE_MIN_MS, XZ_PLC_DEBOUNCE_MAX_MS)
        && in_range_u32(cfg->plc_trigger_timeout_ms, 1U, XZ_TIMEOUT_MAX_MS)
        && in_range_u32(cfg->plc_stuck_high_ms, cfg->plc_debounce_ms + 1U, XZ_TIMEOUT_MAX_MS)
        && in_range_u32(cfg->frame_interbyte_timeout_ms, 1U, XZ_FRAME_TIMEOUT_MAX_MS)
        && (cfg->dedupe_window_ms <= XZ_DEDUPE_WINDOW_MAX_MS)
        && in_range_u32(cfg->move_timeout_ms, 1U, XZ_TIMEOUT_MAX_MS)
        && in_range_u32(cfg->home_timeout_ms, 1U, XZ_TIMEOUT_MAX_MS);
    return timing_ok ? XZ_OK : XZ_ERR_CONFIG;
}
