#ifndef AS5600_LUT_H
#define AS5600_LUT_H

#include "as5600.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 256-entry power-of-2 linearization LUT covering 0..4095 raw counts
 * (16 counts = 1.40625 deg per bin). Each entry stores the deterministic
 * angular error e(theta_meas) = theta_meas - theta_true in Q4 signed
 * fixed-point counts (1/16 LSB = 0.00549 deg resolution).
 *
 * Runtime correction:
 *   corrected_counts = (raw_counts - interp_lut(raw_counts)) mod 4096
 * Total footprint: 512 bytes for the table + small header.
 */
#define AS5600_LUT_SIZE              UINT16_C(256)
#define AS5600_LUT_BIN_SHIFT         UINT8_C(4)
#define AS5600_LUT_BIN_MASK          UINT16_C(0x000F)
#define AS5600_LUT_FRAC_BITS         UINT8_C(4)
#define AS5600_LUT_FRAC_SCALE        INT32_C(16)
#define AS5600_LUT_MIN_STOPS         UINT16_C(16)
#define AS5600_LUT_MAX_HARMONICS     UINT8_C(8)
#define AS5600_LUT_DEFAULT_HARMONICS UINT8_C(4)
#define AS5600_LUT_MAGIC             UINT32_C(0x41354C54) /* "A5LT" */
#define AS5600_LUT_VERSION           UINT16_C(1)

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint8_t harmonics;
    uint8_t valid;
    uint32_t inl_before_p2p_mdeg;
    uint32_t inl_after_p2p_mdeg;
    int16_t offset_q4[AS5600_LUT_SIZE];
    uint32_t crc32;
} as5600_lut_t;

typedef struct
{
    float inl_before_p2p_deg;
    float inl_before_rms_deg;
    float inl_after_p2p_deg;
    float inl_after_rms_deg;
    float fwd_rev_hyst_rms_deg;
    float harmonic_amp_deg[AS5600_LUT_MAX_HARMONICS];
    int8_t detected_sign;
} as5600_lut_metrics_t;

/* Clear a LUT to an identity pass-through (valid = 0). */
void as5600_lut_reset(as5600_lut_t *lut);

/* Compute IEEE 802.3 CRC32 over the LUT header and offset table. */
uint32_t as5600_lut_crc32(const as5600_lut_t *lut);

/* Verify magic, version, valid flag, harmonic count, and CRC32. */
bool as5600_lut_is_valid(const as5600_lut_t *lut);

/*
 * Build a Fourier-smoothed 256-bin LUT from a bidirectional (CW + CCW)
 * open-loop stepper calibration sweep.
 *
 * Parameters:
 *   lut          - Destination LUT struct (populated and CRC-sealed on OK).
 *   ref_deg      - Commanded reference angles in degrees at each stop.
 *   cw_raw       - Forward (CW) AS5600 RAW_ANGLE readings (0..4095).
 *   ccw_raw      - Reverse (CCW) AS5600 RAW_ANGLE readings (0..4095), or NULL
 *                  for a single-direction sweep. When provided, CW and CCW are
 *                  circularly averaged at each stop to cancel friction/backlash.
 *   n_stops      - Number of stops (>= AS5600_LUT_MIN_STOPS and > 2*max_harmonic+1).
 *   encoder_sign - +1 if raw increases with ref_deg, -1 if opposite, or 0 to
 *                  auto-detect from the sweep progression.
 *   max_harmonic - Highest spatial harmonic to fit (1..AS5600_LUT_MAX_HARMONICS).
 *   metrics_out  - Optional summary metrics (may be NULL).
 */
as5600_result_t as5600_lut_build_cw_ccw(
    as5600_lut_t *lut,
    const float *ref_deg,
    const uint16_t *cw_raw,
    const uint16_t *ccw_raw,
    uint16_t n_stops,
    int8_t encoder_sign,
    uint8_t max_harmonic,
    as5600_lut_metrics_t *metrics_out);

/*
 * Fast O(1) runtime linearization (integer-only, branchless bin lookup).
 * Returns corrected 12-bit counts in [0, 4095]. If lut is NULL or invalid,
 * returns raw_counts & 0x0FFFU unchanged.
 */
uint16_t as5600_lut_apply(const as5600_lut_t *lut, uint16_t raw_counts);

/*
 * Sub-LSB runtime linearization returning Q4 fixed-point counts in [0, 65535]
 * (where 65536 = 4096 counts = 360 deg, resolution = 1/16 LSB = 0.00549 deg).
 */
uint16_t as5600_lut_apply_q4(const as5600_lut_t *lut, uint16_t raw_counts);

/*
 * Wrap-safe circular mean of n raw 12-bit angle samples in [0, 4095].
 * Returns 0 when samples == NULL or n == 0.
 */
uint16_t as5600_lut_circular_mean_u12(const uint16_t *samples, size_t n);

#ifdef __cplusplus
}
#endif

#endif
