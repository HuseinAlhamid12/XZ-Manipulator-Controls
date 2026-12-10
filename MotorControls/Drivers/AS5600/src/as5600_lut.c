#include "as5600_lut.h"

#include <math.h>
#include <string.h>

#define AS5600_COUNTS_PER_REV      4096.0
#define AS5600_HALF_REV_COUNTS     2048.0
#define AS5600_DEG_PER_REV         360.0
#define AS5600_TWO_PI              6.28318530717958647692
#define AS5600_LUT_MAX_PARAMS      (2U * AS5600_LUT_MAX_HARMONICS + 1U)
#define AS5600_LUT_PIVOT_EPS       1e-12

/* C99 compile-time layout assertions matching Python struct.pack("<IHBBII256h") */
typedef char as5600_lut_size_check_[(sizeof(as5600_lut_t) == 532U) ? 1 : -1];
typedef char as5600_lut_crc_offset_check_[(offsetof(as5600_lut_t, crc32) == 528U) ? 1 : -1];

static double wrap_signed_counts(double diff)
{
    double w = fmod(diff + AS5600_HALF_REV_COUNTS, AS5600_COUNTS_PER_REV);
    if (w < 0.0)
    {
        w += AS5600_COUNTS_PER_REV;
    }
    return w - AS5600_HALF_REV_COUNTS;
}

static double wrap_positive_counts(double val)
{
    double w = fmod(val, AS5600_COUNTS_PER_REV);
    if (w < 0.0)
    {
        w += AS5600_COUNTS_PER_REV;
    }
    return w;
}

static int16_t clamp_round_q4(double counts)
{
    const double scaled = counts * (double)AS5600_LUT_FRAC_SCALE;
    double rounded = (scaled >= 0.0) ? floor(scaled + 0.5) : ceil(scaled - 0.5);

    if (rounded > 32767.0)
    {
        rounded = 32767.0;
    }
    else if (rounded < -32768.0)
    {
        rounded = -32768.0;
    }
    return (int16_t)rounded;
}

/*
 * Reflected IEEE 802.3 CRC32 (poly 0xEDB88320), nibble-table driven: two
 * 16-entry lookups per byte instead of eight conditional shift/xor steps,
 * for 64 bytes of const table. Bit-identical to the bitwise/zlib reference.
 */
static uint32_t crc32_update(uint32_t crc, const uint8_t *buf, size_t len)
{
    static const uint32_t nibble_table[16] = {
        UINT32_C(0x00000000), UINT32_C(0x1DB71064), UINT32_C(0x3B6E20C8),
        UINT32_C(0x26D930AC), UINT32_C(0x76DC4190), UINT32_C(0x6B6B51F4),
        UINT32_C(0x4DB26158), UINT32_C(0x5005713C), UINT32_C(0xEDB88320),
        UINT32_C(0xF00F9344), UINT32_C(0xD6D6A3E8), UINT32_C(0xCB61B38C),
        UINT32_C(0x9B64C2B0), UINT32_C(0x86D3D2D4), UINT32_C(0xA00AE278),
        UINT32_C(0xBDBDF21C)};
    size_t i = 0U;

    for (i = 0U; i < len; ++i)
    {
        crc ^= (uint32_t)buf[i];
        crc = (crc >> 4U) ^ nibble_table[crc & UINT32_C(0x0F)];
        crc = (crc >> 4U) ^ nibble_table[crc & UINT32_C(0x0F)];
    }
    return crc;
}

static bool solve_linear_system(
    double a[AS5600_LUT_MAX_PARAMS][AS5600_LUT_MAX_PARAMS],
    double b[AS5600_LUT_MAX_PARAMS],
    double x[AS5600_LUT_MAX_PARAMS],
    uint32_t n)
{
    uint32_t col = 0U;

    for (col = 0U; col < n; ++col)
    {
        uint32_t pivot_row = col;
        double pivot_abs = fabs(a[col][col]);
        uint32_t row = 0U;

        for (row = col + 1U; row < n; ++row)
        {
            const double cand = fabs(a[row][col]);
            if (cand > pivot_abs)
            {
                pivot_abs = cand;
                pivot_row = row;
            }
        }
        if (pivot_abs < AS5600_LUT_PIVOT_EPS)
        {
            return false;
        }
        if (pivot_row != col)
        {
            uint32_t k = 0U;
            double tmp_b = b[col];
            b[col] = b[pivot_row];
            b[pivot_row] = tmp_b;
            for (k = col; k < n; ++k)
            {
                double tmp = a[col][k];
                a[col][k] = a[pivot_row][k];
                a[pivot_row][k] = tmp;
            }
        }
        for (row = col + 1U; row < n; ++row)
        {
            const double factor = a[row][col] / a[col][col];
            uint32_t k = 0U;
            a[row][col] = 0.0;
            for (k = col + 1U; k < n; ++k)
            {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }

    for (uint32_t rev = 0U; rev < n; ++rev)
    {
        const uint32_t row = n - 1U - rev;
        double sum = b[row];
        uint32_t k = 0U;
        for (k = row + 1U; k < n; ++k)
        {
            sum -= a[row][k] * x[k];
        }
        x[row] = sum / a[row][row];
    }

    return true;
}

static int8_t detect_encoder_sign(
    const float *ref_deg, const uint16_t *cw_raw, uint16_t n_stops)
{
    double dot = 0.0;
    uint16_t i = 0U;

    for (i = 1U; i < n_stops; ++i)
    {
        const double d_ref = (double)ref_deg[i] - (double)ref_deg[i - 1U];
        const double d_raw = wrap_signed_counts(
            (double)(cw_raw[i] & AS5600_ANGLE_MAX) -
            (double)(cw_raw[i - 1U] & AS5600_ANGLE_MAX));
        dot += d_ref * d_raw;
    }
    return (dot < 0.0) ? (int8_t)(-1) : (int8_t)(1);
}

void as5600_lut_reset(as5600_lut_t *lut)
{
    if (lut != NULL)
    {
        (void)memset(lut, 0, sizeof(*lut));
    }
}

uint32_t as5600_lut_crc32(const as5600_lut_t *lut)
{
    uint32_t crc = UINT32_C(0xFFFFFFFF);

    if (lut == NULL)
    {
        return 0U;
    }
    /* Hash all fields preceding crc32 in struct layout. */
    crc = crc32_update(crc, (const uint8_t *)lut, offsetof(as5600_lut_t, crc32));
    return crc ^ UINT32_C(0xFFFFFFFF);
}

bool as5600_lut_is_valid(const as5600_lut_t *lut)
{
    if (lut == NULL)
    {
        return false;
    }
    if ((lut->magic != AS5600_LUT_MAGIC) ||
        (lut->version != AS5600_LUT_VERSION) ||
        (lut->valid != UINT8_C(1)) ||
        (lut->harmonics == 0U) ||
        (lut->harmonics > AS5600_LUT_MAX_HARMONICS))
    {
        return false;
    }
    return as5600_lut_crc32(lut) == lut->crc32;
}

as5600_result_t as5600_lut_build_cw_ccw(
    as5600_lut_t *lut,
    const float *ref_deg,
    const uint16_t *cw_raw,
    const uint16_t *ccw_raw,
    uint16_t n_stops,
    int8_t encoder_sign,
    uint8_t max_harmonic,
    as5600_lut_metrics_t *metrics_out)
{
    const uint32_t n_params = (2U * (uint32_t)max_harmonic) + 1U;
    double ata[AS5600_LUT_MAX_PARAMS][AS5600_LUT_MAX_PARAMS];
    double atb[AS5600_LUT_MAX_PARAMS];
    double coeff[AS5600_LUT_MAX_PARAMS];
    double basis[AS5600_LUT_MAX_PARAMS];
    int8_t sign = encoder_sign;
    double ref0_counts = 0.0;
    double meas0_counts = 0.0;
    double sum_err = 0.0;
    double hyst_sq_sum = 0.0;
    uint16_t i = 0U;
    uint32_t r = 0U;
    uint32_t c = 0U;

    if ((lut == NULL) || (ref_deg == NULL) || (cw_raw == NULL) ||
        (n_stops < AS5600_LUT_MIN_STOPS) ||
        (max_harmonic == 0U) || (max_harmonic > AS5600_LUT_MAX_HARMONICS) ||
        ((uint32_t)n_stops <= n_params) ||
        ((encoder_sign != (int8_t)(-1)) && (encoder_sign != (int8_t)0) &&
         (encoder_sign != (int8_t)1)))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    for (i = 0U; i < n_stops; ++i)
    {
        if ((cw_raw[i] > AS5600_ANGLE_MAX) ||
            ((ccw_raw != NULL) && (ccw_raw[i] > AS5600_ANGLE_MAX)))
        {
            return AS5600_ERROR_DATA;
        }
    }

    if (sign == 0)
    {
        sign = detect_encoder_sign(ref_deg, cw_raw, n_stops);
    }

    (void)memset(ata, 0, sizeof(ata));
    (void)memset(atb, 0, sizeof(atb));
    (void)memset(coeff, 0, sizeof(coeff));

    /* Establish anchor from stop 0 to unwrap relative to ref_deg[0]. */
    ref0_counts = ((double)ref_deg[0] * AS5600_COUNTS_PER_REV) / AS5600_DEG_PER_REV;
    if (ccw_raw != NULL)
    {
        const double d_dir = wrap_signed_counts(
            (double)ccw_raw[0] - (double)cw_raw[0]);
        meas0_counts = wrap_positive_counts((double)cw_raw[0] + (0.5 * d_dir));
    }
    else
    {
        meas0_counts = (double)cw_raw[0];
    }

    /* Pass 1: compute mean residual DC offset and CW/CCW hysteresis RMS. */
    for (i = 0U; i < n_stops; ++i)
    {
        double meas_i = (double)cw_raw[i];
        double ref_i_counts =
            ((double)ref_deg[i] * AS5600_COUNTS_PER_REV) / AS5600_DEG_PER_REV;
        double expected_i = meas0_counts + ((double)sign * (ref_i_counts - ref0_counts));
        double err_i = 0.0;

        if (ccw_raw != NULL)
        {
            const double d_dir = wrap_signed_counts(
                (double)ccw_raw[i] - (double)cw_raw[i]);
            meas_i = wrap_positive_counts((double)cw_raw[i] + (0.5 * d_dir));
            hyst_sq_sum += d_dir * d_dir;
        }
        err_i = wrap_signed_counts(meas_i - expected_i);
        sum_err += err_i;
    }

    const double mean_err = sum_err / (double)n_stops;

    /* Pass 2: assemble normal equations A^T A x = A^T b in measured-angle space. */
    double min_before = 1e9;
    double max_before = -1e9;
    double sq_before = 0.0;

    for (i = 0U; i < n_stops; ++i)
    {
        double meas_i = (double)cw_raw[i];
        double ref_i_counts =
            ((double)ref_deg[i] * AS5600_COUNTS_PER_REV) / AS5600_DEG_PER_REV;
        double expected_i = meas0_counts + ((double)sign * (ref_i_counts - ref0_counts));
        double err_i = 0.0;
        double theta_rad = 0.0;
        uint8_t h = 0U;

        if (ccw_raw != NULL)
        {
            const double d_dir = wrap_signed_counts(
                (double)ccw_raw[i] - (double)cw_raw[i]);
            meas_i = wrap_positive_counts((double)cw_raw[i] + (0.5 * d_dir));
        }

        err_i = wrap_signed_counts(meas_i - expected_i) - mean_err;
        if (err_i < min_before)
        {
            min_before = err_i;
        }
        if (err_i > max_before)
        {
            max_before = err_i;
        }
        sq_before += err_i * err_i;

        theta_rad = (AS5600_TWO_PI * meas_i) / AS5600_COUNTS_PER_REV;
        basis[0] = 1.0;
        for (h = 1U; h <= max_harmonic; ++h)
        {
            const double ang = (double)h * theta_rad;
            basis[(2U * (uint32_t)h) - 1U] = cos(ang);
            basis[2U * (uint32_t)h] = sin(ang);
        }

        for (r = 0U; r < n_params; ++r)
        {
            atb[r] += basis[r] * err_i;
            for (c = r; c < n_params; ++c)
            {
                ata[r][c] += basis[r] * basis[c];
            }
        }
    }

    for (r = 0U; r < n_params; ++r)
    {
        for (c = 0U; c < r; ++c)
        {
            ata[r][c] = ata[c][r];
        }
    }

    if (!solve_linear_system(ata, atb, coeff, n_params))
    {
        return AS5600_ERROR_DATA;
    }

    /* Bake fitted harmonic curve into 256 uniform bin edges (raw = 16 * bin). */
    as5600_lut_t candidate;
    as5600_lut_reset(&candidate);
    candidate.magic = AS5600_LUT_MAGIC;
    candidate.version = AS5600_LUT_VERSION;
    candidate.harmonics = max_harmonic;

    for (uint16_t bin = 0U; bin < AS5600_LUT_SIZE; ++bin)
    {
        const double theta_rad =
            (AS5600_TWO_PI * (double)bin) / (double)AS5600_LUT_SIZE;
        double val = coeff[0];
        uint8_t h = 0U;

        for (h = 1U; h <= max_harmonic; ++h)
        {
            const double ang = (double)h * theta_rad;
            val += (coeff[(2U * (uint32_t)h) - 1U] * cos(ang)) +
                   (coeff[2U * (uint32_t)h] * sin(ang));
        }
        candidate.offset_q4[bin] = clamp_round_q4(val);
    }

    candidate.valid = UINT8_C(1);

    /* Pass 3: evaluate post-LUT residual across all calibration stops. */
    double min_after = 1e9;
    double max_after = -1e9;
    double sq_after = 0.0;

    for (i = 0U; i < n_stops; ++i)
    {
        double meas_i = (double)cw_raw[i];
        double ref_i_counts =
            ((double)ref_deg[i] * AS5600_COUNTS_PER_REV) / AS5600_DEG_PER_REV;
        double expected_i = meas0_counts + ((double)sign * (ref_i_counts - ref0_counts));
        uint16_t meas_u16 = 0U;
        uint16_t corr_q4 = 0U;
        double corr_counts = 0.0;
        double err_after = 0.0;

        if (ccw_raw != NULL)
        {
            const double d_dir = wrap_signed_counts(
                (double)ccw_raw[i] - (double)cw_raw[i]);
            meas_i = wrap_positive_counts((double)cw_raw[i] + (0.5 * d_dir));
        }
        meas_u16 = (uint16_t)((uint32_t)floor(meas_i + 0.5) & AS5600_ANGLE_MAX);
        corr_q4 = as5600_lut_apply_q4(&candidate, meas_u16);
        corr_counts = (double)corr_q4 / (double)AS5600_LUT_FRAC_SCALE;
        err_after = wrap_signed_counts(corr_counts - expected_i) - mean_err;

        if (err_after < min_after)
        {
            min_after = err_after;
        }
        if (err_after > max_after)
        {
            max_after = err_after;
        }
        sq_after += err_after * err_after;
    }

    const double deg_per_cnt = AS5600_DEG_PER_REV / AS5600_COUNTS_PER_REV;
    const double p2p_before_deg = (max_before - min_before) * deg_per_cnt;
    const double p2p_after_deg = (max_after - min_after) * deg_per_cnt;

    candidate.inl_before_p2p_mdeg = (uint32_t)floor((p2p_before_deg * 1000.0) + 0.5);
    candidate.inl_after_p2p_mdeg = (uint32_t)floor((p2p_after_deg * 1000.0) + 0.5);
    candidate.crc32 = as5600_lut_crc32(&candidate);

    *lut = candidate;

    if (metrics_out != NULL)
    {
        uint8_t h = 0U;
        (void)memset(metrics_out, 0, sizeof(*metrics_out));
        metrics_out->inl_before_p2p_deg = (float)p2p_before_deg;
        metrics_out->inl_before_rms_deg =
            (float)(sqrt(sq_before / (double)n_stops) * deg_per_cnt);
        metrics_out->inl_after_p2p_deg = (float)p2p_after_deg;
        metrics_out->inl_after_rms_deg =
            (float)(sqrt(sq_after / (double)n_stops) * deg_per_cnt);
        metrics_out->fwd_rev_hyst_rms_deg =
            (ccw_raw != NULL)
                ? (float)(sqrt(hyst_sq_sum / (double)n_stops) * deg_per_cnt)
                : 0.0f;
        metrics_out->detected_sign = sign;
        for (h = 1U; h <= max_harmonic; ++h)
        {
            const double ak = coeff[(2U * (uint32_t)h) - 1U];
            const double bk = coeff[2U * (uint32_t)h];
            metrics_out->harmonic_amp_deg[h - 1U] =
                (float)(hypot(ak, bk) * deg_per_cnt);
        }
    }

    return AS5600_OK;
}

/*
 * Hot-path gate: the full CRC32 audit lives in as5600_lut_is_valid() and runs
 * once at load/boot; per-sample calls only check the cheap header sentinels.
 */
static bool lut_is_armed(const as5600_lut_t *lut)
{
    return (lut != NULL) && (lut->magic == AS5600_LUT_MAGIC) &&
           (lut->valid == UINT8_C(1));
}

static int32_t lut_interp_q8(const as5600_lut_t *lut, uint16_t raw)
{
    const uint32_t idx = (uint32_t)raw >> AS5600_LUT_BIN_SHIFT;
    const uint32_t next_idx = (idx + 1U) & (uint32_t)(AS5600_LUT_SIZE - 1U);
    const int32_t frac = (int32_t)((uint32_t)raw & (uint32_t)AS5600_LUT_BIN_MASK);
    const int32_t c0 = (int32_t)lut->offset_q4[idx];
    const int32_t c1 = (int32_t)lut->offset_q4[next_idx];

    /* Q4 * 16 = Q8 fixed-point counts (1/256 LSB); one multiply-accumulate.
     * Multiply (not <<) keeps negative c0 well-defined in C99. */
    return (c0 * AS5600_LUT_FRAC_SCALE) + ((c1 - c0) * frac);
}

/*
 * Round v / 2^shift half away from zero without right-shifting a negative
 * value (implementation-defined in C99): shift the magnitude, restore sign.
 * |v| <= 2^19 here, so negation cannot overflow; compiles to conditional
 * selects (IT blocks on Cortex-M7), not branches.
 */
static int32_t round_shift_away(int32_t v, uint32_t shift)
{
    const uint32_t half = UINT32_C(1) << (shift - 1U);
    const uint32_t mag = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
    const int32_t q = (int32_t)((mag + half) >> shift);

    return (v < 0) ? -q : q;
}

uint16_t as5600_lut_apply(const as5600_lut_t *lut, uint16_t raw_counts)
{
    const uint16_t raw = raw_counts & AS5600_ANGLE_MAX;
    int32_t corr = 0;

    if (!lut_is_armed(lut))
    {
        return raw;
    }

    corr = round_shift_away(lut_interp_q8(lut, raw), 8U);
    return (uint16_t)((uint32_t)((int32_t)raw - corr) & (uint32_t)AS5600_ANGLE_MAX);
}

uint16_t as5600_lut_apply_q4(const as5600_lut_t *lut, uint16_t raw_counts)
{
    const uint16_t raw = raw_counts & AS5600_ANGLE_MAX;
    const int32_t raw_q4 = (int32_t)raw * AS5600_LUT_FRAC_SCALE;
    int32_t corr_q4 = 0;

    if (!lut_is_armed(lut))
    {
        return (uint16_t)raw_q4;
    }

    corr_q4 = round_shift_away(lut_interp_q8(lut, raw), 4U);
    return (uint16_t)((uint32_t)(raw_q4 - corr_q4) & UINT32_C(0xFFFF));
}

uint16_t as5600_lut_circular_mean_u12(const uint16_t *samples, size_t n)
{
    double sum_s = 0.0;
    double sum_c = 0.0;
    double angle = 0.0;
    size_t i = 0U;

    if ((samples == NULL) || (n == 0U))
    {
        return 0U;
    }
    for (i = 0U; i < n; ++i)
    {
        const double rad =
            (AS5600_TWO_PI * (double)(samples[i] & AS5600_ANGLE_MAX)) / AS5600_COUNTS_PER_REV;
        sum_s += sin(rad);
        sum_c += cos(rad);
    }
    angle = atan2(sum_s, sum_c);
    if (angle < 0.0)
    {
        angle += AS5600_TWO_PI;
    }
    return (uint16_t)((uint32_t)floor(((angle * AS5600_COUNTS_PER_REV) / AS5600_TWO_PI) + 0.5) &
                      (uint32_t)AS5600_ANGLE_MAX);
}
