#ifndef XZ_KINEMATICS_H
#define XZ_KINEMATICS_H

/*
 * Pure integer unit conversions for the X (belt), Z (leadscrew) and R
 * (1:1 spur gear) axes, soft-limit checks and bin selection. No floating
 * point; every conversion is overflow-checked.
 */

#include "xz_config.h"

/** Vision class ids carried in the PICK frame. */
#define XZ_CLASS_NON_ELCO   0U  /**< Non-capacitor / unclassified: reject bin, no rotation. */
#define XZ_CLASS_GOOD       1U  /**< Elco Benar (correct polarity): pass bin, no rotation. */
#define XZ_CLASS_REVERSED   2U  /**< Elco Terbalik (reversed): rotate, then pass bin. */
#define XZ_CLASS_MAX        XZ_CLASS_REVERSED

/** Absolute X position (0.1 mm) to absolute usteps (exactly 64 per 0.1 mm). */
XZ_NODISCARD xz_err_t xz_kin_x_01mm_to_steps(int32_t x_01mm, int32_t *out_steps);
/** Absolute Z position (0.1 mm) to absolute usteps (exactly 320 per 0.1 mm). */
XZ_NODISCARD xz_err_t xz_kin_z_01mm_to_steps(int32_t z_01mm, int32_t *out_steps);

/**
 * Fold any angle (0.1 deg) to the equivalent shortest-path rotation.
 * Values already in [-1800, 1800] are returned unchanged (both half-turn
 * signs are honored); others fold into (-1800, 1800].
 */
int32_t xz_kin_r_fold_01deg(int32_t angle_01deg);

/**
 * Relative R rotation (0.1 deg) to relative usteps after shortest-path fold:
 * round-half-away-from-zero of corr * 25600 / 3600 == corr * 64 / 9.
 * Result magnitude never exceeds 12800 (half a turn).
 */
XZ_NODISCARD xz_err_t xz_kin_r_01deg_to_steps(int32_t corr_01deg, int32_t *out_steps);

/** True when x lies within the configured X soft limits (inclusive). */
bool xz_kin_x_within_limits(const xz_config_t *cfg, int32_t x_01mm);
/** True when z lies within the configured Z soft limits (inclusive). */
bool xz_kin_z_within_limits(const xz_config_t *cfg, int32_t z_01mm);

/**
 * Map a vision class to its destination bin X and whether R must rotate.
 * Returns XZ_ERR_RANGE (outputs untouched) for unknown classes.
 */
XZ_NODISCARD xz_err_t xz_kin_select_bin(uint8_t class_id, const xz_config_t *cfg,
                                        int32_t *out_x_01mm, bool *out_needs_rotate);

#endif /* XZ_KINEMATICS_H */
