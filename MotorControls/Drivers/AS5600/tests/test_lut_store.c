#include "as5600_lut_store.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

typedef struct
{
    uint8_t mem[3U * sizeof(as5600_lut_record_t)];
    uint32_t erases;
    uint32_t programs;
    bool fail_erase;
    bool fail_program;
    bool corrupt_program_byte;
} mock_flash_t;

static void mock_flash_init(mock_flash_t *f)
{
    (void)memset(f, 0, sizeof(*f));
    (void)memset(f->mem, 0xFF, sizeof(f->mem));
}

static bool mock_read(void *ctx, uint32_t offset, uint8_t *dst, size_t len)
{
    const mock_flash_t *f = (const mock_flash_t *)ctx;
    if ((f == NULL) || (dst == NULL) || ((offset + len) > sizeof(f->mem)))
    {
        return false;
    }
    (void)memcpy(dst, f->mem + offset, len);
    return true;
}

static bool mock_erase(void *ctx)
{
    mock_flash_t *f = (mock_flash_t *)ctx;
    if ((f == NULL) || f->fail_erase)
    {
        return false;
    }
    (void)memset(f->mem, 0xFF, sizeof(f->mem));
    f->erases++;
    return true;
}

static bool mock_program(void *ctx, uint32_t offset, const uint8_t data32[32])
{
    mock_flash_t *f = (mock_flash_t *)ctx;
    size_t i = 0U;

    if ((f == NULL) || f->fail_program || ((offset & 31U) != 0U) ||
        ((offset + 32U) > sizeof(f->mem)))
    {
        return false;
    }
    /* Enforce real STM32H7 rule: cannot program over non-erased flashword. */
    for (i = 0U; i < 32U; ++i)
    {
        if (f->mem[offset + i] != 0xFFU)
        {
            return false;
        }
    }
    (void)memcpy(f->mem + offset, data32, 32U);
    if (f->corrupt_program_byte && (offset == 0U))
    {
        f->mem[16] ^= 0x01U;
    }
    f->programs++;
    return true;
}

static void make_synthetic_lut(as5600_lut_t *lut, double amp_h1_deg, double amp_h2_deg)
{
    float ref_deg[50];
    uint16_t cw[50];
    uint16_t ccw[50];
    uint16_t i = 0U;

    for (i = 0U; i < 50U; ++i)
    {
        const double deg = (double)i * 7.2;
        const double rad = deg * (6.28318530717958647692 / 360.0);
        const double err_deg = (amp_h1_deg * sin(rad)) + (amp_h2_deg * cos(2.0 * rad));
        const double meas_cnt = fmod((deg + err_deg) * (4096.0 / 360.0) + 4096.0, 4096.0);
        ref_deg[i] = (float)deg;
        cw[i] = (uint16_t)(((int)floor(meas_cnt + 0.5)) & 0x0FFF);
        ccw[i] = cw[i];
    }
    CHECK(as5600_lut_build_cw_ccw(lut, ref_deg, cw, ccw, 50U, 1, 4U, NULL) == AS5600_OK);
    CHECK(as5600_lut_is_valid(lut));
    CHECK(as5600_lut_is_monotone(lut));
}

static void test_erased_and_dual_axis_rmw(void)
{
    mock_flash_t flash;
    as5600_lut_flash_ops_t ops;
    as5600_lut_store_info_t info;
    as5600_lut_t lut_x, lut_z, loaded;

    mock_flash_init(&flash);
    ops.context = &flash;
    ops.read = mock_read;
    ops.erase_sector = mock_erase;
    ops.program_flashword = mock_program;
    ops.sector_size = (uint32_t)sizeof(flash.mem);

    /* Blank erased flash returns record_valid=false and ERROR_DATA on load */
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(!info.record_valid);
    CHECK(as5600_lut_store_load(&ops, 0U, &loaded) == AS5600_ERROR_DATA);

    make_synthetic_lut(&lut_x, 0.35, 0.25);
    make_synthetic_lut(&lut_z, -0.20, 0.15);

    /* Save X only -> appends to slot 0 with ZERO sector erase on blank flash */
    CHECK(as5600_lut_store_save_axis(&ops, 0U, &lut_x) == AS5600_OK);
    CHECK(flash.erases == 0U);
    CHECK(flash.programs == (sizeof(as5600_lut_record_t) / 32U));
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(info.record_valid && info.seq == 1U);
    CHECK(info.active_slot == 0U && info.total_slots == 3U);
    CHECK(info.axis_valid[0] && !info.axis_valid[1]);

    CHECK(as5600_lut_store_load(&ops, 0U, &loaded) == AS5600_OK);
    CHECK(memcmp(&loaded, &lut_x, sizeof(lut_x)) == 0);
    CHECK(as5600_lut_store_load(&ops, 1U, &loaded) == AS5600_ERROR_DATA);

    /* Save Z -> appends to slot 1 with ZERO erase, preserving X and bumping seq to 2 */
    CHECK(as5600_lut_store_save_axis(&ops, 1U, &lut_z) == AS5600_OK);
    CHECK(flash.erases == 0U);
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(info.record_valid && info.seq == 2U && info.active_slot == 1U);
    CHECK(info.axis_valid[0] && info.axis_valid[1]);

    CHECK(as5600_lut_store_load(&ops, 0U, &loaded) == AS5600_OK);
    CHECK(memcmp(&loaded, &lut_x, sizeof(lut_x)) == 0);
    CHECK(as5600_lut_store_load(&ops, 1U, &loaded) == AS5600_OK);
    CHECK(memcmp(&loaded, &lut_z, sizeof(lut_z)) == 0);

    /* Simulate torn/power-loss write in slot 2: slot 1 must STILL load intact! */
    flash.mem[2U * sizeof(as5600_lut_record_t)] = 0x55U;
    flash.mem[(2U * sizeof(as5600_lut_record_t)) + 16U] = 0xAAU;
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(info.record_valid && info.seq == 2U && info.active_slot == 1U);
    CHECK(as5600_lut_store_load(&ops, 0U, &loaded) == AS5600_OK);
    CHECK(memcmp(&loaded, &lut_x, sizeof(lut_x)) == 0);

    /* Next save sees all 3 slots occupied -> erases sector once and wraps cleanly to slot 0 */
    CHECK(as5600_lut_store_save_axis(&ops, 0U, &lut_x) == AS5600_OK);
    CHECK(flash.erases == 1U);
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(info.record_valid && info.seq == 3U && info.active_slot == 0U);

    /* Single-bit corruption in the only active slot invalidates record CRC */
    flash.mem[100] ^= 0x04U;
    CHECK(as5600_lut_store_load(&ops, 0U, &loaded) == AS5600_ERROR_DATA);
    CHECK(as5600_lut_store_load(&ops, 1U, &loaded) == AS5600_ERROR_DATA);

    /* Clear erases sector cleanly */
    CHECK(as5600_lut_store_clear(&ops) == AS5600_OK);
    CHECK(flash.erases == 2U);
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(!info.record_valid);
}

static void test_error_paths_and_non_monotone_reject(void)
{
    mock_flash_t flash;
    as5600_lut_flash_ops_t ops;
    as5600_lut_t lut, bad_lut;

    mock_flash_init(&flash);
    ops.context = &flash;
    ops.read = mock_read;
    ops.erase_sector = mock_erase;
    ops.program_flashword = mock_program;
    ops.sector_size = (uint32_t)sizeof(as5600_lut_record_t); /* single-slot to test erase failure */

    make_synthetic_lut(&lut, 0.3, 0.2);

    /* Reject bad axis index or invalid LUT */
    as5600_lut_reset(&bad_lut);
    CHECK(as5600_lut_store_save_axis(&ops, 2U, &lut) == AS5600_ERROR_ARGUMENT);
    CHECK(as5600_lut_store_save_axis(&ops, 0U, &bad_lut) == AS5600_ERROR_ARGUMENT);

    /* Reject non-monotone LUT (extreme jump in one bin) */
    bad_lut = lut;
    bad_lut.offset_q4[10] = 4000;
    bad_lut.crc32 = as5600_lut_crc32(&bad_lut);
    CHECK(as5600_lut_is_valid(&bad_lut));
    CHECK(!as5600_lut_is_monotone(&bad_lut));
    CHECK(as5600_lut_store_save_axis(&ops, 0U, &bad_lut) == AS5600_ERROR_ARGUMENT);

    /* Fill slot 0, then trigger erase failure on wrap */
    CHECK(as5600_lut_store_save_axis(&ops, 0U, &lut) == AS5600_OK);
    flash.fail_erase = true;
    CHECK(as5600_lut_store_save_axis(&ops, 0U, &lut) == AS5600_ERROR_IO);
    flash.fail_erase = false;
    /* Read-back verification catches bit flip during program */
    flash.corrupt_program_byte = true;
    CHECK(as5600_lut_store_save_axis(&ops, 0U, &lut) == AS5600_ERROR_VERIFY);
    flash.corrupt_program_byte = false;
}

static void test_clear_axis_rmw(void)
{
    mock_flash_t flash;
    as5600_lut_flash_ops_t ops;
    as5600_lut_t lut_x;
    as5600_lut_t lut_z;
    as5600_lut_t loaded;
    as5600_lut_store_info_t info;

    mock_flash_init(&flash);
    ops.context = &flash;
    ops.read = mock_read;
    ops.erase_sector = mock_erase;
    ops.program_flashword = mock_program;
    ops.sector_size = (uint32_t)sizeof(flash.mem);

    make_synthetic_lut(&lut_x, 0.4, 0.3);
    make_synthetic_lut(&lut_z, -0.25, 0.15);

    CHECK(as5600_lut_store_save_axis(&ops, AS5600_LUT_STORE_AXIS_X, &lut_x) == AS5600_OK);
    CHECK(as5600_lut_store_save_axis(&ops, AS5600_LUT_STORE_AXIS_Z, &lut_z) == AS5600_OK);

    /* Clear X only: Z must survive intact with seq incremented */
    CHECK(as5600_lut_store_clear_axis(&ops, AS5600_LUT_STORE_AXIS_X) == AS5600_OK);
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(info.record_valid);
    CHECK(info.seq == 3U);
    CHECK(info.axis_mask == 0x02U);
    CHECK(!info.axis_valid[AS5600_LUT_STORE_AXIS_X]);
    CHECK(info.axis_valid[AS5600_LUT_STORE_AXIS_Z]);
    CHECK(as5600_lut_store_load(&ops, AS5600_LUT_STORE_AXIS_X, &loaded) == AS5600_ERROR_DATA);
    CHECK(as5600_lut_store_load(&ops, AS5600_LUT_STORE_AXIS_Z, &loaded) == AS5600_OK);
    CHECK(memcmp(&loaded, &lut_z, sizeof(lut_z)) == 0);

    /* Clear Z: no axes remain, sector is erased cleanly */
    CHECK(as5600_lut_store_clear_axis(&ops, AS5600_LUT_STORE_AXIS_Z) == AS5600_OK);
    CHECK(as5600_lut_store_inspect(&ops, &info) == AS5600_OK);
    CHECK(!info.record_valid);
    CHECK(info.axis_mask == 0U);
    CHECK(as5600_lut_store_load(&ops, AS5600_LUT_STORE_AXIS_Z, &loaded) == AS5600_ERROR_DATA);
}

static void test_circular_mean_wrap(void)
{
    const uint16_t wrap_zero[] = {4094U, 4095U, 0U, 1U, 2U};
    const uint16_t wrap_high[] = {4093U, 4094U, 4095U, 0U};
    const uint16_t mid[] = {2047U, 2048U, 2049U};

    CHECK(as5600_lut_circular_mean_u12(NULL, 4U) == 0U);
    CHECK(as5600_lut_circular_mean_u12(wrap_zero, 0U) == 0U);
    CHECK(as5600_lut_circular_mean_u12(wrap_zero, 5U) == 0U);
    CHECK(as5600_lut_circular_mean_u12(wrap_high, 4U) == 4095U ||
          as5600_lut_circular_mean_u12(wrap_high, 4U) == 4094U);
    CHECK(as5600_lut_circular_mean_u12(mid, 3U) == 2048U);
}

int main(void)
{
    test_erased_and_dual_axis_rmw();
    test_error_paths_and_non_monotone_reject();
    test_clear_axis_rmw();
    test_circular_mean_wrap();
    (void)printf("lut_store: %lu checks passed\n", checks);
    return EXIT_SUCCESS;
}
