#include "xz_kinematics.h"

static xz_err_t scale_to_steps(int32_t value, int32_t steps_per_unit, int32_t *out_steps)
{
    if (out_steps == NULL) {
        return XZ_ERR_NULL;
    }
    const int64_t steps = (int64_t)value * (int64_t)steps_per_unit;
    if ((steps < (int64_t)INT32_MIN) || (steps > (int64_t)INT32_MAX)) {
        return XZ_ERR_OVERFLOW;
    }
    *out_steps = (int32_t)steps;
    return XZ_OK;
}

xz_err_t xz_kin_x_01mm_to_steps(int32_t x_01mm, int32_t *out_steps)
{
    return scale_to_steps(x_01mm, XZ_X_STEPS_PER_01MM, out_steps);
}

xz_err_t xz_kin_z_01mm_to_steps(int32_t z_01mm, int32_t *out_steps)
{
    return scale_to_steps(z_01mm, XZ_Z_STEPS_PER_01MM, out_steps);
}

int32_t xz_kin_r_fold_01deg(int32_t angle_01deg)
{
    if ((angle_01deg >= -XZ_R_HALF_TURN_01DEG) && (angle_01deg <= XZ_R_HALF_TURN_01DEG)) {
        return angle_01deg;
    }
    /* C11 '%' truncates toward zero: remainder lies in (-3600, 3600). */
    int32_t folded = angle_01deg % XZ_R_01DEG_PER_REV;
    if (folded > XZ_R_HALF_TURN_01DEG) {
        folded -= XZ_R_01DEG_PER_REV;
    } else if (folded <= -XZ_R_HALF_TURN_01DEG) {
        folded += XZ_R_01DEG_PER_REV;
    } else {
        /* already shortest path */
    }
    return folded;
}

xz_err_t xz_kin_r_01deg_to_steps(int32_t corr_01deg, int32_t *out_steps)
{
    if (out_steps == NULL) {
        return XZ_ERR_NULL;
    }
    const int32_t folded = xz_kin_r_fold_01deg(corr_01deg);
    /* |folded| <= 1800 so |folded * 64| <= 115200: no overflow possible. */
    const int32_t magnitude = (folded < 0) ? -folded : folded;
    const int32_t rounded =
        ((magnitude * XZ_R_STEPS_NUM) + (XZ_R_STEPS_DEN / 2)) / XZ_R_STEPS_DEN;
    *out_steps = (folded < 0) ? -rounded : rounded;
    return XZ_OK;
}

bool xz_kin_x_within_limits(const xz_config_t *cfg, int32_t x_01mm)
{
    return (cfg != NULL) && (x_01mm >= cfg->x_min_01mm) && (x_01mm <= cfg->x_max_01mm);
}

bool xz_kin_z_within_limits(const xz_config_t *cfg, int32_t z_01mm)
{
    return (cfg != NULL) && (z_01mm >= cfg->z_min_01mm) && (z_01mm <= cfg->z_max_01mm);
}

xz_err_t xz_kin_select_bin(uint8_t class_id, const xz_config_t *cfg,
                           int32_t *out_x_01mm, bool *out_needs_rotate)
{
    if ((cfg == NULL) || (out_x_01mm == NULL) || (out_needs_rotate == NULL)) {
        return XZ_ERR_NULL;
    }
    switch (class_id) {
    case XZ_CLASS_GOOD:
        *out_x_01mm = cfg->place_pass_x_01mm;
        *out_needs_rotate = false;
        return XZ_OK;
    case XZ_CLASS_REVERSED:
        *out_x_01mm = cfg->place_pass_x_01mm;
        *out_needs_rotate = true;
        return XZ_OK;
    case XZ_CLASS_NON_ELCO:
        *out_x_01mm = cfg->place_reject_x_01mm;
        *out_needs_rotate = false;
        return XZ_OK;
    default:
        return XZ_ERR_RANGE;
    }
}
