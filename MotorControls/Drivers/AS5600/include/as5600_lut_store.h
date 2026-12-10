#ifndef AS5600_LUT_STORE_H
#define AS5600_LUT_STORE_H

#include "as5600_lut.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Persistent dual-axis AS5600 LUT storage record.
 *
 * Designed for STM32H7 256-bit (32-byte) flashword programming:
 *   - Total size is exactly 1088 bytes (34 x 32-byte flashwords), zero padding.
 *   - Protected by an outer IEEE 802.3 CRC32 plus each axis's own LUT CRC32.
 *   - Hardware-abstracted via as5600_lut_flash_ops_t for full host unit testing.
 */
#define AS5600_LUT_STORE_MAX_AXES      UINT8_C(2)
#define AS5600_LUT_STORE_AXIS_X        UINT8_C(0)
#define AS5600_LUT_STORE_AXIS_Z        UINT8_C(1)
#define AS5600_LUT_STORE_FLASHWORD     UINT32_C(32)
#define AS5600_LUT_STORE_MAGIC         UINT32_C(0x41354C53) /* "A5LS" */
#define AS5600_LUT_STORE_VERSION       UINT16_C(1)

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint8_t axis_mask;
    uint8_t reserved0;
    uint32_t seq;
    uint32_t reserved1;
    as5600_lut_t axis[AS5600_LUT_STORE_MAX_AXES];
    uint32_t record_crc32;
    uint32_t pad_tail;
} as5600_lut_record_t;

typedef struct
{
    void *context;
    bool (*read)(void *context, uint32_t offset, uint8_t *dst, size_t len);
    bool (*erase_sector)(void *context);
    bool (*program_flashword)(void *context, uint32_t offset, const uint8_t data32[32]);
    /* Total byte size of the backing Flash sector (0 -> single-slot fallback). */
    uint32_t sector_size;
} as5600_lut_flash_ops_t;

typedef struct
{
    bool record_valid;
    uint32_t seq;
    uint8_t axis_mask;
    bool axis_valid[AS5600_LUT_STORE_MAX_AXES];
    uint32_t active_slot;
    uint32_t total_slots;
} as5600_lut_store_info_t;

/* Compute IEEE 802.3 CRC32 over the record header + both axis LUTs. */
uint32_t as5600_lut_record_crc32(const as5600_lut_record_t *rec);

/* Inspect the flash record metadata without modifying flash. */
as5600_result_t as5600_lut_store_inspect(
    const as5600_lut_flash_ops_t *ops,
    as5600_lut_store_info_t *info_out);

/*
 * Load one axis's LUT from flash into lut_out.
 * Returns AS5600_OK if the record and requested axis LUT are both valid;
 * AS5600_ERROR_DATA if erased, corrupt, or that axis has no saved LUT.
 */
as5600_result_t as5600_lut_store_load(
    const as5600_lut_flash_ops_t *ops,
    uint8_t axis_idx,
    as5600_lut_t *lut_out);

/*
 * Save one axis's validated LUT to flash via read-modify-write (preserving
 * the other axis's valid LUT if present), erase, 32-byte flashword program,
 * and full read-back verification.
 */
as5600_result_t as5600_lut_store_save_axis(
    const as5600_lut_flash_ops_t *ops,
    uint8_t axis_idx,
    const as5600_lut_t *lut);

/* Erase the calibration sector so future boots fall back to defaults. */
as5600_result_t as5600_lut_store_clear(const as5600_lut_flash_ops_t *ops);

/* Clear a single axis's saved LUT via read-modify-write (erases sector if none remain). */
as5600_result_t as5600_lut_store_clear_axis(
    const as5600_lut_flash_ops_t *ops,
    uint8_t axis_idx);

/*
 * Verify strict circular monotonicity of a LUT across all 4096 counts
 * (as5600_lut_apply_q4 must step strictly forward mod 65536 on every count).
 */
bool as5600_lut_is_monotone(const as5600_lut_t *lut);

#ifdef __cplusplus
}
#endif

#endif
