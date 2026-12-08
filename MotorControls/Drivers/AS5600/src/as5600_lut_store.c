#include "as5600_lut_store.h"

#include <string.h>

/* C99 compile-time layout assertions: exact 34 x 32-byte STM32H7 flashwords */
typedef char as5600_lut_rec_size_check_[(sizeof(as5600_lut_record_t) == 1088U) ? 1 : -1];
typedef char as5600_lut_rec_align_check_[((sizeof(as5600_lut_record_t) % AS5600_LUT_STORE_FLASHWORD) == 0U) ? 1 : -1];

/* IEEE 802.3 CRC32 (matches as5600_lut.c and Python zlib.crc32). */
static uint32_t store_crc32_bytes(const uint8_t *data, size_t len)
{
    static const uint32_t k_nibble_lut[16] = {
        UINT32_C(0x00000000), UINT32_C(0x1DB71064), UINT32_C(0x3B6E20C8), UINT32_C(0x26D930AC),
        UINT32_C(0x76DC4190), UINT32_C(0x6B6B51F4), UINT32_C(0x4DB26158), UINT32_C(0x5005713C),
        UINT32_C(0xEDB88320), UINT32_C(0xF00F9344), UINT32_C(0xD6D6A3E8), UINT32_C(0xCB61B38C),
        UINT32_C(0x9B64C2B0), UINT32_C(0x86D3D2D4), UINT32_C(0xA00AE278), UINT32_C(0xBDBDF21C),
    };
    uint32_t crc = UINT32_C(0xFFFFFFFF);
    size_t i = 0U;

    for (i = 0U; i < len; ++i)
    {
        crc ^= (uint32_t)data[i];
        crc = (crc >> 4U) ^ k_nibble_lut[crc & UINT32_C(0x0F)];
        crc = (crc >> 4U) ^ k_nibble_lut[crc & UINT32_C(0x0F)];
    }
    return crc ^ UINT32_C(0xFFFFFFFF);
}

uint32_t as5600_lut_record_crc32(const as5600_lut_record_t *rec)
{
    if (rec == NULL)
    {
        return 0U;
    }
    return store_crc32_bytes(
        (const uint8_t *)rec,
        offsetof(as5600_lut_record_t, record_crc32));
}

static bool record_is_valid(const as5600_lut_record_t *rec)
{
    if (rec == NULL)
    {
        return false;
    }
    if ((rec->magic != AS5600_LUT_STORE_MAGIC) ||
        (rec->version != AS5600_LUT_STORE_VERSION) ||
        (rec->axis_mask > UINT8_C(0x03)))
    {
        return false;
    }
    return rec->record_crc32 == as5600_lut_record_crc32(rec);
}

static bool slot_is_erased(const uint8_t *buf, size_t len)
{
    size_t i = 0U;
    for (i = 0U; i < len; ++i)
    {
        if (buf[i] != UINT8_C(0xFF))
        {
            return false;
        }
    }
    return true;
}

static uint32_t store_slot_count(const as5600_lut_flash_ops_t *ops)
{
    if ((ops == NULL) || (ops->sector_size < (uint32_t)sizeof(as5600_lut_record_t)))
    {
        return 1U;
    }
    return ops->sector_size / (uint32_t)sizeof(as5600_lut_record_t);
}

/*
 * Scan all append-only slots in the sector.
 *   - Picks the valid record with the highest seq (survives torn/corrupt tail writes).
 *   - Tracks next_free_slot as the slot index immediately after the last non-erased slot
 *     (or total_slots if the sector is full and requires erase before next write).
 */
static as5600_result_t scan_slots(
    const as5600_lut_flash_ops_t *ops,
    bool *has_valid_out,
    as5600_lut_record_t *best_out,
    uint32_t *best_slot_out,
    uint32_t *next_free_slot_out,
    uint32_t *total_slots_out)
{
    const uint32_t total = store_slot_count(ops);
    as5600_lut_record_t cur;
    bool has_valid = false;
    uint32_t best_slot = 0U;
    uint32_t last_used_plus1 = 0U;
    uint32_t s = 0U;

    if (total_slots_out != NULL)
    {
        *total_slots_out = total;
    }

    for (s = 0U; s < total; ++s)
    {
        const uint32_t offset = s * (uint32_t)sizeof(as5600_lut_record_t);
        (void)memset(&cur, 0, sizeof(cur));
        if (!ops->read(ops->context, offset, (uint8_t *)&cur, sizeof(cur)))
        {
            /* Treat an ECC/read error on a slot as a torn/corrupt used slot and continue scanning */
            last_used_plus1 = s + 1U;
            continue;
        }
        if (slot_is_erased((const uint8_t *)&cur, sizeof(cur)))
        {
            continue;
        }
        last_used_plus1 = s + 1U;
        if (record_is_valid(&cur))
        {
            if (!has_valid || (cur.seq >= best_out->seq))
            {
                if (best_out != NULL)
                {
                    *best_out = cur;
                }
                has_valid = true;
                best_slot = s;
            }
        }
    }

    if (has_valid_out != NULL)
    {
        *has_valid_out = has_valid;
    }
    if (best_slot_out != NULL)
    {
        *best_slot_out = best_slot;
    }
    if (next_free_slot_out != NULL)
    {
        *next_free_slot_out = last_used_plus1;
    }
    return AS5600_OK;
}

static as5600_result_t commit_record(
    const as5600_lut_flash_ops_t *ops,
    const as5600_lut_record_t *rec,
    uint32_t target_slot,
    uint32_t total_slots)
{
    as5600_lut_record_t verify_rec;
    const uint8_t *raw_bytes = (const uint8_t *)rec;
    uint32_t base_offset = 0U;
    uint32_t offset = 0U;

    if (target_slot >= total_slots)
    {
        if (!ops->erase_sector(ops->context))
        {
            return AS5600_ERROR_IO;
        }
        target_slot = 0U;
    }

    base_offset = target_slot * (uint32_t)sizeof(as5600_lut_record_t);
    for (offset = 0U; offset < (uint32_t)sizeof(as5600_lut_record_t); offset += AS5600_LUT_STORE_FLASHWORD)
    {
        if (!ops->program_flashword(ops->context, base_offset + offset, raw_bytes + offset))
        {
            return AS5600_ERROR_IO;
        }
    }

    (void)memset(&verify_rec, 0, sizeof(verify_rec));
    if (!ops->read(ops->context, base_offset, (uint8_t *)&verify_rec, sizeof(verify_rec)))
    {
        return AS5600_ERROR_IO;
    }
    if ((memcmp(rec, &verify_rec, sizeof(*rec)) != 0) || !record_is_valid(&verify_rec))
    {
        return AS5600_ERROR_VERIFY;
    }
    return AS5600_OK;
}

as5600_result_t as5600_lut_store_inspect(
    const as5600_lut_flash_ops_t *ops,
    as5600_lut_store_info_t *info_out)
{
    as5600_lut_record_t rec;
    bool has_valid = false;
    uint32_t best_slot = 0U;
    uint32_t total_slots = 1U;
    uint8_t i = 0U;

    if ((ops == NULL) || (ops->read == NULL) || (info_out == NULL))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    (void)memset(info_out, 0, sizeof(*info_out));
    (void)memset(&rec, 0, sizeof(rec));
    (void)scan_slots(ops, &has_valid, &rec, &best_slot, NULL, &total_slots);
    info_out->total_slots = total_slots;
    if (!has_valid)
    {
        return AS5600_OK;
    }

    info_out->record_valid = true;
    info_out->seq = rec.seq;
    info_out->axis_mask = rec.axis_mask;
    info_out->active_slot = best_slot;
    for (i = 0U; i < AS5600_LUT_STORE_MAX_AXES; ++i)
    {
        const bool bit_set = ((rec.axis_mask & (uint8_t)(UINT8_C(1) << i)) != 0U);
        info_out->axis_valid[i] = bit_set && as5600_lut_is_valid(&rec.axis[i]);
    }
    return AS5600_OK;
}

as5600_result_t as5600_lut_store_load(
    const as5600_lut_flash_ops_t *ops,
    uint8_t axis_idx,
    as5600_lut_t *lut_out)
{
    as5600_lut_record_t rec;
    bool has_valid = false;

    if ((ops == NULL) || (ops->read == NULL) || (lut_out == NULL) ||
        (axis_idx >= AS5600_LUT_STORE_MAX_AXES))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    as5600_lut_reset(lut_out);
    (void)memset(&rec, 0, sizeof(rec));
    (void)scan_slots(ops, &has_valid, &rec, NULL, NULL, NULL);
    if (!has_valid)
    {
        return AS5600_ERROR_DATA;
    }
    if ((rec.axis_mask & (uint8_t)(UINT8_C(1) << axis_idx)) == 0U)
    {
        return AS5600_ERROR_DATA;
    }
    if (!as5600_lut_is_valid(&rec.axis[axis_idx]))
    {
        return AS5600_ERROR_DATA;
    }

    *lut_out = rec.axis[axis_idx];
    return AS5600_OK;
}

as5600_result_t as5600_lut_store_save_axis(
    const as5600_lut_flash_ops_t *ops,
    uint8_t axis_idx,
    const as5600_lut_t *lut)
{
    as5600_lut_record_t existing;
    as5600_lut_record_t rec;
    bool has_valid = false;
    uint32_t next_slot = 0U;
    uint32_t total_slots = 1U;

    if ((ops == NULL) || (ops->read == NULL) || (ops->erase_sector == NULL) ||
        (ops->program_flashword == NULL) || (axis_idx >= AS5600_LUT_STORE_MAX_AXES) ||
        (lut == NULL))
    {
        return AS5600_ERROR_ARGUMENT;
    }
    if (!as5600_lut_is_valid(lut) || !as5600_lut_is_monotone(lut))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    (void)memset(&existing, 0, sizeof(existing));
    (void)scan_slots(ops, &has_valid, &existing, NULL, &next_slot, &total_slots);

    (void)memset(&rec, 0, sizeof(rec));
    if (has_valid)
    {
        rec = existing;
        rec.seq += 1U;
    }
    else
    {
        rec.magic = AS5600_LUT_STORE_MAGIC;
        rec.version = AS5600_LUT_STORE_VERSION;
        rec.axis_mask = 0U;
        rec.seq = 1U;
        as5600_lut_reset(&rec.axis[0]);
        as5600_lut_reset(&rec.axis[1]);
    }

    rec.axis[axis_idx] = *lut;
    rec.axis_mask |= (uint8_t)(UINT8_C(1) << axis_idx);
    rec.reserved0 = 0U;
    rec.reserved1 = 0U;
    rec.pad_tail = 0U;
    rec.record_crc32 = as5600_lut_record_crc32(&rec);

    return commit_record(ops, &rec, next_slot, total_slots);
}

as5600_result_t as5600_lut_store_clear(const as5600_lut_flash_ops_t *ops)
{
    if ((ops == NULL) || (ops->erase_sector == NULL))
    {
        return AS5600_ERROR_ARGUMENT;
    }
    return ops->erase_sector(ops->context) ? AS5600_OK : AS5600_ERROR_IO;
}

as5600_result_t as5600_lut_store_clear_axis(
    const as5600_lut_flash_ops_t *ops,
    uint8_t axis_idx)
{
    as5600_lut_record_t rec;
    bool has_valid = false;
    uint32_t next_slot = 0U;
    uint32_t total_slots = 1U;

    if ((ops == NULL) || (ops->read == NULL) || (ops->erase_sector == NULL) ||
        (ops->program_flashword == NULL) || (axis_idx >= AS5600_LUT_STORE_MAX_AXES))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    (void)memset(&rec, 0, sizeof(rec));
    (void)scan_slots(ops, &has_valid, &rec, NULL, &next_slot, &total_slots);
    if (!has_valid)
    {
        return ops->erase_sector(ops->context) ? AS5600_OK : AS5600_ERROR_IO;
    }

    rec.axis_mask &= (uint8_t)~(UINT8_C(1) << axis_idx);
    as5600_lut_reset(&rec.axis[axis_idx]);
    if (rec.axis_mask == 0U)
    {
        return ops->erase_sector(ops->context) ? AS5600_OK : AS5600_ERROR_IO;
    }

    rec.seq += 1U;
    rec.pad_tail = 0U;
    rec.record_crc32 = as5600_lut_record_crc32(&rec);

    return commit_record(ops, &rec, next_slot, total_slots);
}

bool as5600_lut_is_monotone(const as5600_lut_t *lut)
{
    uint16_t prev = 0U;
    uint16_t c = 0U;
    uint32_t sum = 0U;

    if (!as5600_lut_is_valid(lut))
    {
        return false;
    }

    prev = as5600_lut_apply_q4(lut, AS5600_ANGLE_MAX);
    for (c = 0U; c <= AS5600_ANGLE_MAX; ++c)
    {
        const uint16_t cur = as5600_lut_apply_q4(lut, c);
        const uint16_t step = (uint16_t)(cur - prev);
        if ((step == 0U) || (step >= UINT16_C(32768)))
        {
            return false;
        }
        sum += (uint32_t)step;
        prev = cur;
    }
    return sum == UINT32_C(65536);
}
