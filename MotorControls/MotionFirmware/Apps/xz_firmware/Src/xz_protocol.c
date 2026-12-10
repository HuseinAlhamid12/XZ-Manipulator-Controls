#include "xz_protocol.h"

/* ---- Little-endian helpers ------------------------------------------------ */

static uint16_t get_u16(const uint8_t *b)
{
    return (uint16_t)((uint16_t)b[0] | (uint16_t)((uint16_t)b[1] << 8U));
}

static int16_t get_i16(const uint8_t *b)
{
    const uint16_t u = get_u16(b);
    const int32_t value = (u <= (uint16_t)INT16_MAX) ? (int32_t)u : ((int32_t)u - 65536);
    return (int16_t)value;
}

static void put_u8(uint8_t *b, uint8_t v)
{
    b[0] = v;
}

static void put_u16(uint8_t *b, uint16_t v)
{
    b[0] = (uint8_t)(v & 0xFFU);
    b[1] = (uint8_t)(v >> 8U);
}

static void put_i16(uint8_t *b, int16_t v)
{
    put_u16(b, (uint16_t)v);
}

static void put_u32(uint8_t *b, uint32_t v)
{
    put_u16(b, (uint16_t)(v & 0xFFFFU));
    put_u16(&b[2], (uint16_t)(v >> 16U));
}

static void put_i32(uint8_t *b, int32_t v)
{
    put_u32(b, (uint32_t)v);
}

/* ---- CRC ------------------------------------------------------------------ */

uint16_t xz_crc16_ccitt_update(uint16_t crc, uint8_t byte)
{
    uint16_t c = (uint16_t)(crc ^ (uint16_t)((uint16_t)byte << 8U));
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        const bool msb = (c & 0x8000U) != 0U;
        c = (uint16_t)(c << 1U);
        if (msb) {
            c = (uint16_t)(c ^ XZ_CRC16_POLY);
        }
    }
    return c;
}

uint16_t xz_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = (uint16_t)XZ_CRC16_INIT;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0U; i < len; ++i) {
        crc = xz_crc16_ccitt_update(crc, data[i]);
    }
    return crc;
}

/* ---- Host command frame --------------------------------------------------- */

bool xz_proto_cmd_valid(const xz_cmd_t *cmd)
{
    return (cmd != NULL)
        && (cmd->command_type >= XZ_CMD_PICK) && (cmd->command_type <= XZ_CMD_HOME)
        && (cmd->class_id <= XZ_FRAME_CLASS_MAX)
        && (cmd->angle_01deg < XZ_FRAME_ANGLE_LIMIT)
        && (cmd->corr_01deg >= XZ_FRAME_CORR_MIN) && (cmd->corr_01deg <= XZ_FRAME_CORR_MAX);
}

xz_err_t xz_proto_encode_command(const xz_cmd_t *cmd, uint8_t out[XZ_FRAME_SIZE])
{
    if ((cmd == NULL) || (out == NULL)) {
        return XZ_ERR_NULL;
    }
    if (!xz_proto_cmd_valid(cmd)) {
        return XZ_ERR_RANGE;
    }
    out[0] = XZ_FRAME_SOF0;
    out[1] = XZ_FRAME_SOF1;
    out[2] = cmd->command_type;
    put_u16(&out[3], cmd->obj_id);
    out[5] = cmd->class_id;
    put_i16(&out[6], cmd->x_01mm);
    put_i16(&out[8], cmd->y_01mm);
    put_u16(&out[10], cmd->angle_01deg);
    put_i16(&out[12], cmd->corr_01deg);
    put_u16(&out[14], xz_crc16_ccitt(out, XZ_FRAME_CRC_SPAN));
    out[16] = XZ_FRAME_EOF0;
    out[17] = XZ_FRAME_EOF1;
    return XZ_OK;
}

xz_err_t xz_proto_parser_init(xz_proto_parser_t *p, uint32_t timeout_ms)
{
    if (p == NULL) {
        return XZ_ERR_NULL;
    }
    if (timeout_ms == 0U) {
        return XZ_ERR_RANGE;
    }
    *p = (xz_proto_parser_t){.timeout_ms = timeout_ms};
    return XZ_OK;
}

void xz_proto_parser_tick(xz_proto_parser_t *p, uint32_t now_ms)
{
    if ((p != NULL) && (p->used > 0U)
        && ((uint32_t)(now_ms - p->last_byte_ms) >= p->timeout_ms)) {
        p->used = 0U;
        ++p->timeout_resets;
    }
}

/* Keep the longest suffix of a rejected candidate that may start a frame. */
static void parser_recover(xz_proto_parser_t *p)
{
    ++p->resyncs;
    for (uint8_t i = 1U; (uint8_t)(i + 1U) < p->used; ++i) {
        if ((p->buf[i] == XZ_FRAME_SOF0) && (p->buf[i + 1U] == XZ_FRAME_SOF1)) {
            const uint8_t keep = (uint8_t)(p->used - i);
            for (uint8_t j = 0U; j < keep; ++j) {
                p->buf[j] = p->buf[(uint8_t)(i + j)];
            }
            p->used = keep;
            return;
        }
    }
    if (p->buf[p->used - 1U] == XZ_FRAME_SOF0) {
        p->buf[0] = XZ_FRAME_SOF0;
        p->used = 1U;
    } else {
        p->used = 0U;
    }
}

static xz_proto_result_t parser_decode(const xz_proto_parser_t *p, xz_cmd_t *cmd)
{
    const uint8_t *b = p->buf;
    if ((b[16] != XZ_FRAME_EOF0) || (b[17] != XZ_FRAME_EOF1)) {
        return XZ_PROTO_FORMAT_ERR;
    }
    if (get_u16(&b[14]) != xz_crc16_ccitt(b, XZ_FRAME_CRC_SPAN)) {
        return XZ_PROTO_CRC_ERR;
    }
    cmd->command_type = b[2];
    cmd->obj_id = get_u16(&b[3]);
    cmd->class_id = b[5];
    cmd->x_01mm = get_i16(&b[6]);
    cmd->y_01mm = get_i16(&b[8]);
    cmd->angle_01deg = get_u16(&b[10]);
    cmd->corr_01deg = get_i16(&b[12]);
    return xz_proto_cmd_valid(cmd) ? XZ_PROTO_FRAME_OK : XZ_PROTO_FORMAT_ERR;
}

xz_proto_result_t xz_proto_parser_feed(xz_proto_parser_t *p, uint8_t byte,
                                       uint32_t now_ms, xz_cmd_t *out)
{
    if ((p == NULL) || (out == NULL)) {
        return XZ_PROTO_NONE;
    }
    xz_proto_parser_tick(p, now_ms);
    p->last_byte_ms = now_ms;
    if (p->used == 0U) {
        if (byte == XZ_FRAME_SOF0) {
            p->buf[0] = byte;
            p->used = 1U;
        }
        return XZ_PROTO_NONE;
    }
    if ((p->used == 1U) && (byte != XZ_FRAME_SOF1)) {
        ++p->resyncs;
        p->used = (byte == XZ_FRAME_SOF0) ? 1U : 0U;
        return XZ_PROTO_NONE;
    }
    p->buf[p->used] = byte;
    ++p->used;
    if (p->used < XZ_FRAME_SIZE) {
        return XZ_PROTO_NONE;
    }
    xz_cmd_t cmd = {0};
    const xz_proto_result_t result = parser_decode(p, &cmd);
    switch (result) {
    case XZ_PROTO_FRAME_OK:
        *out = cmd;
        ++p->frames_ok;
        p->used = 0U;
        break;
    case XZ_PROTO_CRC_ERR:
        ++p->crc_errors;
        parser_recover(p);
        break;
    case XZ_PROTO_FORMAT_ERR:
        ++p->format_errors;
        parser_recover(p);
        break;
    case XZ_PROTO_NONE:
    default:
        /* Unreachable: decode only yields the three outcomes above. */
        ++p->format_errors;
        p->used = 0U;
        return XZ_PROTO_FORMAT_ERR;
    }
    return result;
}

/* ---- Duplicate suppression ------------------------------------------------ */

xz_err_t xz_dedupe_init(xz_dedupe_t *d, uint32_t window_ms)
{
    if (d == NULL) {
        return XZ_ERR_NULL;
    }
    *d = (xz_dedupe_t){.window_ms = window_ms};
    return XZ_OK;
}

static bool dedupe_live(const xz_dedupe_t *d, uint32_t i, uint32_t now_ms)
{
    return d->used[i] && ((uint32_t)(now_ms - d->accepted_ms[i]) < d->window_ms);
}

bool xz_dedupe_is_duplicate(xz_dedupe_t *d, uint16_t obj_id, uint32_t now_ms)
{
    if ((d == NULL) || (d->window_ms == 0U)) {
        return false;
    }
    for (uint32_t i = 0U; i < XZ_DEDUPE_CAPACITY; ++i) {
        if ((d->obj_id[i] == obj_id) && dedupe_live(d, i, now_ms)) {
            ++d->suppressed;
            return true;
        }
    }
    return false;
}

void xz_dedupe_record(xz_dedupe_t *d, uint16_t obj_id, uint32_t now_ms)
{
    if ((d == NULL) || (d->window_ms == 0U)) {
        return;
    }
    uint32_t slot = d->next & (XZ_DEDUPE_CAPACITY - 1U);
    bool reuse = false;
    for (uint32_t i = 0U; i < XZ_DEDUPE_CAPACITY; ++i) {
        if (d->used[i] && (d->obj_id[i] == obj_id)) {
            slot = i;
            reuse = true;
            break;
        }
    }
    d->obj_id[slot] = obj_id;
    d->accepted_ms[slot] = now_ms;
    d->used[slot] = true;
    if (!reuse) {
        ++d->next;
    }
}

void xz_dedupe_forget(xz_dedupe_t *d, uint16_t obj_id)
{
    if (d == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < XZ_DEDUPE_CAPACITY; ++i) {
        if (d->used[i] && (d->obj_id[i] == obj_id)) {
            d->used[i] = false;
        }
    }
}

void xz_dedupe_expire(xz_dedupe_t *d, uint32_t now_ms)
{
    if (d == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < XZ_DEDUPE_CAPACITY; ++i) {
        if (d->used[i] && !dedupe_live(d, i, now_ms)) {
            d->used[i] = false;
        }
    }
}

/* ---- Diagnostic records ---------------------------------------------------- */

static xz_err_t record_begin(const xz_reply_header_t *hdr, uint8_t type, uint16_t payload_len,
                             uint8_t phase_count, uint8_t *out, size_t capacity)
{
    const size_t len = (size_t)XZ_REPLY_HEADER_LEN + payload_len + XZ_REPLY_TRAILER_LEN;
    if (capacity < len) {
        return XZ_ERR_BUFFER;
    }
    for (size_t i = 0U; i < len; ++i) {
        out[i] = 0U;
    }
    out[0] = XZ_REPLY_SOF0;
    out[1] = XZ_REPLY_SOF1;
    out[2] = XZ_REPLY_VERSION;
    out[3] = type;
    put_u16(&out[4], payload_len);
    put_u32(&out[6], hdr->record_seq);
    put_u32(&out[10], hdr->timestamp_ms);
    put_u32(&out[14], hdr->command_seq);
    put_u32(&out[18], hdr->home_epoch);
    put_u32(&out[22], hdr->status_bits);
    put_u16(&out[26], hdr->command.obj_id);
    out[28] = hdr->command.class_id;
    out[29] = hdr->command.command_type;
    put_i16(&out[30], hdr->command.x_01mm);
    put_i16(&out[32], hdr->command.y_01mm);
    put_u16(&out[34], hdr->command.angle_01deg);
    put_i16(&out[36], hdr->command.corr_01deg);
    out[38] = phase_count;
    out[39] = hdr->config_id;
    return XZ_OK;
}

static size_t record_finish(uint8_t *out, uint16_t payload_len)
{
    const size_t crc_at = (size_t)XZ_REPLY_HEADER_LEN + payload_len;
    put_u16(&out[crc_at], xz_crc16_ccitt(&out[2], crc_at - 2U));
    out[crc_at + 2U] = XZ_FRAME_EOF0;
    out[crc_at + 3U] = XZ_FRAME_EOF1;
    return crc_at + XZ_REPLY_TRAILER_LEN;
}

#define XZ_PACK_FIELD(t, n, o) put_##t(&p[o], s->n);

static void pack_phase(uint8_t *p, const xz_diag_phase_t *s)
{
    XZ_DIAG_PHASE_FIELDS(XZ_PACK_FIELD)
}

static void pack_home(uint8_t *p, const xz_diag_home_t *s)
{
    XZ_DIAG_HOME_FIELDS(XZ_PACK_FIELD)
}

static void pack_status(uint8_t *p, const xz_diag_status_t *s)
{
    XZ_DIAG_STATUS_FIELDS(XZ_PACK_FIELD)
}

#undef XZ_PACK_FIELD

xz_err_t xz_proto_encode_status(const xz_reply_header_t *hdr, const xz_diag_status_t *status,
                                uint8_t *out, size_t capacity, size_t *out_len)
{
    if ((hdr == NULL) || (status == NULL) || (out == NULL) || (out_len == NULL)) {
        return XZ_ERR_NULL;
    }
    const uint16_t payload = (uint16_t)XZ_REPLY_STATUS_PAYLOAD_LEN;
    const xz_err_t err = record_begin(hdr, XZ_REPLY_STATUS, payload, 0U, out, capacity);
    if (err != XZ_OK) {
        return err;
    }
    pack_status(&out[XZ_REPLY_HEADER_LEN], status);
    *out_len = record_finish(out, payload);
    return XZ_OK;
}

xz_err_t xz_proto_encode_home_result(const xz_reply_header_t *hdr,
                                     const xz_diag_home_t home[XZ_REPLY_HOME_AXES],
                                     uint8_t *out, size_t capacity, size_t *out_len)
{
    if ((hdr == NULL) || (home == NULL) || (out == NULL) || (out_len == NULL)) {
        return XZ_ERR_NULL;
    }
    const uint16_t payload = (uint16_t)XZ_REPLY_HOME_PAYLOAD_LEN;
    const xz_err_t err = record_begin(hdr, XZ_REPLY_HOME_RESULT, payload, 0U, out, capacity);
    if (err != XZ_OK) {
        return err;
    }
    for (size_t i = 0U; i < XZ_REPLY_HOME_AXES; ++i) {
        pack_home(&out[XZ_REPLY_HEADER_LEN + (i * XZ_REPLY_HOME_AXIS_LEN)], &home[i]);
    }
    *out_len = record_finish(out, payload);
    return XZ_OK;
}

xz_err_t xz_proto_encode_command_result(const xz_reply_header_t *hdr, uint8_t phase_count,
                                        const xz_diag_phase_t phases[XZ_REPLY_PHASES],
                                        uint8_t *out, size_t capacity, size_t *out_len)
{
    if ((hdr == NULL) || (phases == NULL) || (out == NULL) || (out_len == NULL)) {
        return XZ_ERR_NULL;
    }
    if (phase_count > XZ_REPLY_PHASES) {
        return XZ_ERR_RANGE;
    }
    const uint16_t payload = (uint16_t)XZ_REPLY_COMMAND_PAYLOAD_LEN;
    const xz_err_t err =
        record_begin(hdr, XZ_REPLY_COMMAND_RESULT, payload, phase_count, out, capacity);
    if (err != XZ_OK) {
        return err;
    }
    for (size_t i = 0U; i < XZ_REPLY_PHASES; ++i) {
        pack_phase(&out[XZ_REPLY_HEADER_LEN + (i * XZ_REPLY_PHASE_LEN)], &phases[i]);
    }
    *out_len = record_finish(out, payload);
    return XZ_OK;
}
