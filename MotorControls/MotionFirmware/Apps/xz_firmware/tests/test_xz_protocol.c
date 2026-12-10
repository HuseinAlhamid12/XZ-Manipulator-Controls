#include "test_util.h"

#include "xz_protocol.h"

/* ---- helpers --------------------------------------------------------------- */

static uint16_t le16(const uint8_t *b)
{
    return (uint16_t)((uint16_t)b[0] | (uint16_t)((uint16_t)b[1] << 8U));
}

static uint32_t le32(const uint8_t *b)
{
    return (uint32_t)le16(b) | ((uint32_t)le16(&b[2]) << 16U);
}

static void put16(uint8_t *b, uint16_t v)
{
    b[0] = (uint8_t)(v & 0xFFU);
    b[1] = (uint8_t)(v >> 8U);
}

/* Independent bitwise CRC-16/CCITT-FALSE reference. */
static uint16_t ref_crc(const uint8_t *d, size_t n)
{
    uint32_t crc = 0xFFFFU;
    for (size_t i = 0U; i < n; ++i) {
        crc ^= (uint32_t)d[i] << 8U;
        for (int bit = 0; bit < 8; ++bit) {
            crc = ((crc & 0x8000U) != 0U) ? (((crc << 1U) ^ 0x1021U) & 0xFFFFU)
                                          : ((crc << 1U) & 0xFFFFU);
        }
    }
    return (uint16_t)crc;
}

/* Hand-assemble a frame, bypassing encoder validation, with a correct CRC and tail. */
static void build_frame(uint8_t f[XZ_FRAME_SIZE], uint8_t type, uint16_t obj, uint8_t cls,
                        int16_t x, int16_t y, uint16_t angle, int16_t corr)
{
    f[0] = 0xAAU;
    f[1] = 0x55U;
    f[2] = type;
    put16(&f[3], obj);
    f[5] = cls;
    put16(&f[6], (uint16_t)x);
    put16(&f[8], (uint16_t)y);
    put16(&f[10], angle);
    put16(&f[12], (uint16_t)corr);
    put16(&f[14], ref_crc(f, 14U));
    f[16] = 0x0DU;
    f[17] = 0x0AU;
}

static xz_cmd_t make_cmd(uint8_t type, uint16_t obj, uint8_t cls)
{
    const xz_cmd_t cmd = {
        .command_type = type,
        .obj_id = obj,
        .class_id = cls,
        .x_01mm = 800,
        .y_01mm = -25,
        .angle_01deg = 1234U,
        .corr_01deg = -321,
    };
    return cmd;
}

/*
 * Feed a whole frame one byte per millisecond. Every byte before the last must
 * report NONE; returns the verdict on the final byte.
 */
static xz_proto_result_t feed_frame(xz_proto_parser_t *p, const uint8_t *f, size_t n,
                                    uint32_t start_ms, xz_cmd_t *out)
{
    xz_proto_result_t r = XZ_PROTO_NONE;
    for (size_t i = 0U; i < n; ++i) {
        r = xz_proto_parser_feed(p, f[i], start_ms + (uint32_t)i, out);
        if (i + 1U < n) {
            XZ_CHECK_EQ(r, XZ_PROTO_NONE);
        }
    }
    return r;
}

static xz_proto_parser_t new_parser(void)
{
    xz_proto_parser_t p;
    XZ_CHECK_EQ(xz_proto_parser_init(&p, 20U), XZ_OK);
    return p;
}

/* ---- CRC -------------------------------------------------------------------- */

static void test_crc16_known_vectors(void)
{
    static const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    XZ_CHECK_EQ(xz_crc16_ccitt(check, sizeof(check)), 0x29B1);
    XZ_CHECK_EQ(xz_crc16_ccitt(check, 0U), 0xFFFF);
    XZ_CHECK_EQ(xz_crc16_ccitt(NULL, 5U), 0xFFFF);

    uint16_t crc = XZ_CRC16_INIT;
    for (size_t i = 0U; i < sizeof(check); ++i) {
        crc = xz_crc16_ccitt_update(crc, check[i]);
    }
    XZ_CHECK_EQ(crc, 0x29B1);

    uint8_t blob[64];
    for (size_t i = 0U; i < sizeof(blob); ++i) {
        blob[i] = (uint8_t)((i * 37U) + 11U);
        XZ_CHECK_EQ(xz_crc16_ccitt(blob, i + 1U), ref_crc(blob, i + 1U));
    }
}

/* ---- Command frames ---------------------------------------------------------- */

static void test_encode_layout_is_exact(void)
{
    const xz_cmd_t cmd = {.command_type = XZ_CMD_PICK, .obj_id = 0x1234U, .class_id = 1U,
                          .x_01mm = -100, .y_01mm = 300, .angle_01deg = 3599U,
                          .corr_01deg = -1800};
    uint8_t f[XZ_FRAME_SIZE];
    XZ_CHECK_EQ(xz_proto_encode_command(&cmd, f), XZ_OK);
    static const uint8_t body[14] = {0xAA, 0x55, 0x01, 0x34, 0x12, 0x01, 0x9C,
                                     0xFF, 0x2C, 0x01, 0x0F, 0x0E, 0xF8, 0xF8};
    XZ_CHECK(memcmp(f, body, sizeof(body)) == 0);
    XZ_CHECK_EQ(le16(&f[14]), ref_crc(body, sizeof(body)));
    XZ_CHECK_EQ(f[16], 0x0D);
    XZ_CHECK_EQ(f[17], 0x0A);
}

static void test_valid_commands_round_trip(void)
{
    static const uint8_t types[] = {XZ_CMD_PICK, XZ_CMD_STATUS, XZ_CMD_ABORT, XZ_CMD_HOME};
    xz_proto_parser_t p = new_parser();
    uint32_t t = 0U;
    for (size_t i = 0U; i < sizeof(types); ++i) {
        const xz_cmd_t in = make_cmd(types[i], (uint16_t)(0xBEE0U + i), (uint8_t)(i % 3U));
        uint8_t f[XZ_FRAME_SIZE];
        xz_cmd_t out;
        (void)memset(&out, 0xCC, sizeof(out));
        XZ_CHECK_EQ(xz_proto_encode_command(&in, f), XZ_OK);
        XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), t, &out), XZ_PROTO_FRAME_OK);
        XZ_CHECK_EQ(out.command_type, in.command_type);
        XZ_CHECK_EQ(out.obj_id, in.obj_id);
        XZ_CHECK_EQ(out.class_id, in.class_id);
        XZ_CHECK_EQ(out.x_01mm, in.x_01mm);
        XZ_CHECK_EQ(out.y_01mm, in.y_01mm);
        XZ_CHECK_EQ(out.angle_01deg, in.angle_01deg);
        XZ_CHECK_EQ(out.corr_01deg, in.corr_01deg);
        t += 100U;
    }
    XZ_CHECK_EQ(p.frames_ok, 4U);
    XZ_CHECK_EQ(p.crc_errors + p.format_errors + p.timeout_resets, 0U);
}

static void test_field_boundaries_accepted(void)
{
    xz_proto_parser_t p = new_parser();
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out;
    build_frame(f, XZ_CMD_PICK, 0xFFFFU, 2U, INT16_MIN, INT16_MAX, 3599U, 1800);
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), 0U, &out), XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(out.x_01mm, INT16_MIN);
    XZ_CHECK_EQ(out.y_01mm, INT16_MAX);
    XZ_CHECK_EQ(out.corr_01deg, 1800);
    build_frame(f, XZ_CMD_HOME, 0U, 0U, 0, 0, 0U, -1800);
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), 100U, &out), XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(out.corr_01deg, -1800);
}

static void test_bad_crc_rejected_then_parser_recovers(void)
{
    xz_proto_parser_t p = new_parser();
    uint8_t bad[XZ_FRAME_SIZE];
    uint8_t good[XZ_FRAME_SIZE];
    const xz_cmd_t sentinel = make_cmd(XZ_CMD_ABORT, 77U, 1U);
    xz_cmd_t out = sentinel;
    build_frame(bad, XZ_CMD_PICK, 5U, 0U, 100, 0, 10U, 0);
    bad[14] = (uint8_t)(bad[14] ^ 0x01U);
    XZ_CHECK_EQ(feed_frame(&p, bad, sizeof(bad), 0U, &out), XZ_PROTO_CRC_ERR);
    XZ_CHECK_EQ(p.crc_errors, 1U);
    XZ_CHECK_EQ(out.obj_id, sentinel.obj_id); /* never written on error */
    XZ_CHECK_EQ(out.command_type, sentinel.command_type);

    /* Corrupt payload byte instead of the CRC field. */
    build_frame(bad, XZ_CMD_PICK, 5U, 0U, 100, 0, 10U, 0);
    bad[7] = (uint8_t)(bad[7] ^ 0x80U);
    XZ_CHECK_EQ(feed_frame(&p, bad, sizeof(bad), 50U, &out), XZ_PROTO_CRC_ERR);
    XZ_CHECK_EQ(p.crc_errors, 2U);

    build_frame(good, XZ_CMD_PICK, 6U, 1U, 120, 0, 20U, 5);
    XZ_CHECK_EQ(feed_frame(&p, good, sizeof(good), 100U, &out), XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(out.obj_id, 6U);
    XZ_CHECK_EQ(p.frames_ok, 1U);
}

/* Golden host vector (VisionSystem uart_protocol): CRC-16/CCITT-FALSE over bytes 0..13. */
static void test_golden_vector_and_legacy_crc_rejected(void)
{
    static const uint8_t golden[XZ_FRAME_SIZE] = {0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0xDC, 0x05,
                                                  0xE8, 0x03, 0x00, 0x00, 0x00, 0x00, 0x9A, 0x74,
                                                  0x0D, 0x0A};
    XZ_CHECK_EQ(xz_crc16_ccitt(golden, XZ_FRAME_CRC_SPAN), 0x749A);
    XZ_CHECK_EQ(le16(&golden[14]), 0x749A);

    xz_proto_parser_t p = new_parser();
    xz_cmd_t out;
    (void)memset(&out, 0, sizeof(out));
    XZ_CHECK_EQ(feed_frame(&p, golden, sizeof(golden), 0U, &out), XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(out.command_type, XZ_CMD_PICK);
    XZ_CHECK_EQ(out.obj_id, 1U);
    XZ_CHECK_EQ(out.class_id, 1U);
    XZ_CHECK_EQ(out.x_01mm, 1500);
    XZ_CHECK_EQ(out.y_01mm, 1000);
    XZ_CHECK_EQ(out.angle_01deg, 0U);
    XZ_CHECK_EQ(out.corr_01deg, 0);

    /* The encoder reproduces the golden bytes exactly. */
    uint8_t enc[XZ_FRAME_SIZE];
    XZ_CHECK_EQ(xz_proto_encode_command(&out, enc), XZ_OK);
    XZ_CHECK(memcmp(enc, golden, sizeof(golden)) == 0);

    /* Legacy payload-only CRC (bytes 2..13, 0x82BB) must be rejected. */
    uint8_t legacy[XZ_FRAME_SIZE];
    (void)memcpy(legacy, golden, sizeof(legacy));
    XZ_CHECK_EQ(xz_crc16_ccitt(&golden[2], XZ_FRAME_CRC_SPAN - 2U), 0x82BB);
    put16(&legacy[14], 0x82BBU);
    xz_cmd_t untouched = make_cmd(XZ_CMD_ABORT, 77U, 0U);
    out = untouched;
    XZ_CHECK_EQ(feed_frame(&p, legacy, sizeof(legacy), 100U, &out), XZ_PROTO_CRC_ERR);
    XZ_CHECK_EQ(p.crc_errors, 1U);
    XZ_CHECK_EQ(out.obj_id, untouched.obj_id);
}

static void test_bad_tail_rejected(void)
{
    xz_proto_parser_t p = new_parser();
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out = make_cmd(XZ_CMD_STATUS, 1U, 0U);
    build_frame(f, XZ_CMD_PICK, 5U, 0U, 100, 0, 10U, 0);
    f[17] = 0x0BU;
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), 0U, &out), XZ_PROTO_FORMAT_ERR);
    build_frame(f, XZ_CMD_PICK, 5U, 0U, 100, 0, 10U, 0);
    f[16] = 0x00U;
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), 100U, &out), XZ_PROTO_FORMAT_ERR);
    XZ_CHECK_EQ(p.format_errors, 2U);
    XZ_CHECK_EQ(p.frames_ok, 0U);
    XZ_CHECK_EQ(out.obj_id, 1U);
}

static void test_out_of_range_fields_rejected_despite_valid_crc(void)
{
    struct {
        uint8_t type;
        uint8_t cls;
        uint16_t angle;
        int16_t corr;
    } const bad[] = {
        {0U, 0U, 0U, 0},                       /* command_type 0 */
        {5U, 0U, 0U, 0},                       /* command_type 5 */
        {0xFFU, 0U, 0U, 0},                    /* command_type 255 */
        {XZ_CMD_PICK, 3U, 0U, 0},              /* class_id > 2 */
        {XZ_CMD_PICK, 255U, 0U, 0},
        {XZ_CMD_PICK, 0U, 3600U, 0},           /* angle_01deg >= 3600 */
        {XZ_CMD_PICK, 0U, 0xFFFFU, 0},
        {XZ_CMD_PICK, 0U, 0U, 1801},           /* corr outside [-1800, 1800] */
        {XZ_CMD_PICK, 0U, 0U, -1801},
        {XZ_CMD_PICK, 0U, 0U, INT16_MAX},
        {XZ_CMD_PICK, 0U, 0U, INT16_MIN},
    };
    xz_proto_parser_t p = new_parser();
    uint32_t t = 0U;
    for (size_t i = 0U; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        uint8_t f[XZ_FRAME_SIZE];
        xz_cmd_t out = make_cmd(XZ_CMD_STATUS, 9U, 0U);
        build_frame(f, bad[i].type, 1U, bad[i].cls, 0, 0, bad[i].angle, bad[i].corr);
        XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), t, &out), XZ_PROTO_FORMAT_ERR);
        XZ_CHECK_EQ(out.obj_id, 9U);
        t += 100U;
    }
    XZ_CHECK_EQ(p.format_errors, sizeof(bad) / sizeof(bad[0]));
    XZ_CHECK_EQ(p.frames_ok, 0U);
}

static void test_cmd_valid_and_encoder_agree(void)
{
    xz_cmd_t cmd = make_cmd(XZ_CMD_PICK, 1U, 2U);
    uint8_t f[XZ_FRAME_SIZE];
    XZ_CHECK(xz_proto_cmd_valid(&cmd));
    XZ_CHECK(!xz_proto_cmd_valid(NULL));
    cmd.class_id = 3U;
    XZ_CHECK(!xz_proto_cmd_valid(&cmd));
    XZ_CHECK_EQ(xz_proto_encode_command(&cmd, f), XZ_ERR_RANGE);
    cmd.class_id = 0U;
    cmd.angle_01deg = 3600U;
    XZ_CHECK_EQ(xz_proto_encode_command(&cmd, f), XZ_ERR_RANGE);
    cmd.angle_01deg = 0U;
    cmd.corr_01deg = 1801;
    XZ_CHECK_EQ(xz_proto_encode_command(&cmd, f), XZ_ERR_RANGE);
    cmd.corr_01deg = 0;
    cmd.command_type = 0U;
    XZ_CHECK_EQ(xz_proto_encode_command(&cmd, f), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_proto_encode_command(NULL, f), XZ_ERR_NULL);
    cmd.command_type = XZ_CMD_HOME;
    XZ_CHECK_EQ(xz_proto_encode_command(&cmd, NULL), XZ_ERR_NULL);
}

static void test_interbyte_timeout_resync(void)
{
    xz_proto_parser_t p = new_parser();
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out;
    build_frame(f, XZ_CMD_PICK, 42U, 1U, 500, 0, 100U, 90);

    /* Truncated frame: 10 of 18 bytes, then silence. */
    for (size_t i = 0U; i < 10U; ++i) {
        XZ_CHECK_EQ(xz_proto_parser_feed(&p, f[i], (uint32_t)i, &out), XZ_PROTO_NONE);
    }
    XZ_CHECK_EQ(p.used, 10U);

    /* A complete frame arriving after the gap must decode cleanly on its own. */
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), 100U, &out), XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(out.obj_id, 42U);
    XZ_CHECK_EQ(p.timeout_resets, 1U);
    XZ_CHECK_EQ(p.crc_errors + p.format_errors, 0U);
}

static void test_interbyte_timeout_is_measured_between_bytes(void)
{
    xz_proto_parser_t p = new_parser(); /* 20 ms */
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out;
    build_frame(f, XZ_CMD_HOME, 3U, 0U, 0, 0, 0U, 0);
    /* 19 ms gaps keep the frame alive for far longer than 20 ms in total. */
    xz_proto_result_t r = XZ_PROTO_NONE;
    for (size_t i = 0U; i < sizeof(f); ++i) {
        r = xz_proto_parser_feed(&p, f[i], (uint32_t)(i * 19U), &out);
    }
    XZ_CHECK_EQ(r, XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(p.timeout_resets, 0U);
}

static void test_tick_expires_stale_partial_frame(void)
{
    xz_proto_parser_t p = new_parser();
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out;
    build_frame(f, XZ_CMD_ABORT, 1U, 0U, 0, 0, 0U, 0);
    for (size_t i = 0U; i < 8U; ++i) {
        XZ_CHECK_EQ(xz_proto_parser_feed(&p, f[i], 1000U + (uint32_t)i, &out), XZ_PROTO_NONE);
    }
    xz_proto_parser_tick(&p, 1007U + 19U);
    XZ_CHECK_EQ(p.used, 8U);
    xz_proto_parser_tick(&p, 1007U + 20U);
    XZ_CHECK_EQ(p.used, 0U);
    XZ_CHECK_EQ(p.timeout_resets, 1U);
    xz_proto_parser_tick(&p, 5000U); /* idle parser: no spurious reset */
    XZ_CHECK_EQ(p.timeout_resets, 1U);
    xz_proto_parser_tick(NULL, 0U);
}

static void test_parser_timestamp_wraparound(void)
{
    xz_proto_parser_t p = new_parser(); /* 20 ms */
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out;
    build_frame(f, XZ_CMD_PICK, 42U, 1U, 500, 0, 100U, 90);

    /* A frame fed 1 ms/byte straddling the uint32_t wrap is never timed out. */
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), UINT32_MAX - 8U, &out), XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(out.obj_id, 42U);
    XZ_CHECK_EQ(p.timeout_resets, 0U);

    /* A gap spanning the wrap that exceeds the timeout resyncs on the new frame. */
    for (size_t i = 0U; i < 6U; ++i) {
        XZ_CHECK_EQ(xz_proto_parser_feed(&p, f[i], (UINT32_MAX - 10U) + (uint32_t)i, &out),
                    XZ_PROTO_NONE); /* last byte at 0xFFFFFFFF - 5 */
    }
    XZ_CHECK_EQ(p.used, 6U);
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), 30U, &out), XZ_PROTO_FRAME_OK); /* ~36 ms later */
    XZ_CHECK_EQ(p.timeout_resets, 1U);
    XZ_CHECK_EQ(p.crc_errors + p.format_errors, 0U);

    /* A gap inside the timeout across the wrap keeps the partial frame. */
    for (size_t i = 0U; i < 6U; ++i) {
        XZ_CHECK_EQ(xz_proto_parser_feed(&p, f[i], UINT32_MAX - 20U + (uint32_t)i, &out),
                    XZ_PROTO_NONE); /* last byte at UINT32_MAX - 15 */
    }
    XZ_CHECK_EQ(p.used, 6U);
    xz_proto_parser_tick(&p, 3U); /* 19 ms after last byte, across wrap */
    XZ_CHECK_EQ(p.used, 6U);
    xz_proto_parser_tick(&p, 4U); /* 20 ms: expires */
    XZ_CHECK_EQ(p.used, 0U);
    XZ_CHECK_EQ(p.timeout_resets, 2U);
}

static void test_garbage_and_overlapping_preambles(void)
{
    xz_proto_parser_t p = new_parser();
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out;
    build_frame(f, XZ_CMD_PICK, 11U, 0U, 400, 0, 0U, 0);

    static const uint8_t noise[] = {0x00, 0x55, 0xFF, 0x0D, 0x0A, 0x12};
    uint32_t t = 0U;
    for (size_t i = 0U; i < sizeof(noise); ++i) {
        XZ_CHECK_EQ(xz_proto_parser_feed(&p, noise[i], t++, &out), XZ_PROTO_NONE);
    }
    /* "AA AA 55 ..." : the first AA must not hide the real preamble. */
    XZ_CHECK_EQ(xz_proto_parser_feed(&p, 0xAAU, t++, &out), XZ_PROTO_NONE);
    XZ_CHECK_EQ(feed_frame(&p, f, sizeof(f), t, &out), XZ_PROTO_FRAME_OK);
    XZ_CHECK_EQ(out.obj_id, 11U);
}

static void test_resync_on_frame_embedded_in_rejected_candidate(void)
{
    xz_proto_parser_t p = new_parser();
    uint8_t f[XZ_FRAME_SIZE];
    xz_cmd_t out;
    build_frame(f, XZ_CMD_PICK, 21U, 2U, 700, 0, 0U, 0);

    /* 5 bytes of a lost frame, immediately followed by a complete one. */
    xz_proto_result_t r = XZ_PROTO_NONE;
    uint32_t t = 0U;
    for (size_t i = 0U; i < 5U; ++i) {
        r = xz_proto_parser_feed(&p, f[i], t++, &out);
        XZ_CHECK_EQ(r, XZ_PROTO_NONE);
    }
    unsigned ok = 0U;
    unsigned errors = 0U;
    for (size_t i = 0U; i < sizeof(f); ++i) {
        r = xz_proto_parser_feed(&p, f[i], t++, &out);
        if (r == XZ_PROTO_FRAME_OK) {
            ++ok;
        } else if (r != XZ_PROTO_NONE) {
            ++errors;
        }
    }
    XZ_CHECK_EQ(ok, 1U);
    XZ_CHECK_EQ(errors, 1U);
    XZ_CHECK_EQ(out.obj_id, 21U);
    XZ_CHECK_EQ(p.resyncs, 1U);
}

static void test_parser_init_and_null_guards(void)
{
    xz_proto_parser_t p;
    xz_cmd_t out;
    XZ_CHECK_EQ(xz_proto_parser_init(NULL, 20U), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_proto_parser_init(&p, 0U), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_proto_parser_init(&p, 20U), XZ_OK);
    XZ_CHECK_EQ(xz_proto_parser_feed(NULL, 0xAAU, 0U, &out), XZ_PROTO_NONE);
    XZ_CHECK_EQ(xz_proto_parser_feed(&p, 0xAAU, 0U, NULL), XZ_PROTO_NONE);
}

/* ---- Duplicate suppression ---------------------------------------------------- */

static void test_dedupe_window(void)
{
    xz_dedupe_t d;
    XZ_CHECK_EQ(xz_dedupe_init(&d, 2000U), XZ_OK);
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 5U, 100U));
    xz_dedupe_record(&d, 5U, 100U);
    XZ_CHECK(xz_dedupe_is_duplicate(&d, 5U, 100U));
    XZ_CHECK(xz_dedupe_is_duplicate(&d, 5U, 100U + 1999U));
    XZ_CHECK_EQ(d.suppressed, 2U);
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 6U, 150U)); /* other ids unaffected */
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 5U, 100U + 2000U)); /* window elapsed */
    XZ_CHECK_EQ(d.suppressed, 2U);

    /* Re-recording refreshes the entry instead of consuming another slot. */
    xz_dedupe_record(&d, 5U, 5000U);
    XZ_CHECK(xz_dedupe_is_duplicate(&d, 5U, 6000U));
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 5U, 7000U));
}

static void test_dedupe_disabled_and_null(void)
{
    xz_dedupe_t d;
    XZ_CHECK_EQ(xz_dedupe_init(NULL, 1U), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_dedupe_init(&d, 0U), XZ_OK);
    xz_dedupe_record(&d, 1U, 0U);
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 1U, 0U));
    XZ_CHECK(!xz_dedupe_is_duplicate(NULL, 1U, 0U));
    xz_dedupe_record(NULL, 1U, 0U);
    xz_dedupe_expire(NULL, 0U);
}

static void test_dedupe_forget_allows_retry(void)
{
    xz_dedupe_t d;
    XZ_CHECK_EQ(xz_dedupe_init(&d, 2000U), XZ_OK);
    xz_dedupe_record(&d, 5U, 100U);
    xz_dedupe_record(&d, 6U, 100U);
    XZ_CHECK(xz_dedupe_is_duplicate(&d, 5U, 200U));
    xz_dedupe_forget(&d, 5U);
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 5U, 200U));
    XZ_CHECK(xz_dedupe_is_duplicate(&d, 6U, 200U)); /* other ids untouched */
    xz_dedupe_forget(&d, 99U); /* unknown id: no effect */
    xz_dedupe_forget(NULL, 5U);
    xz_dedupe_record(&d, 5U, 300U);
    XZ_CHECK(xz_dedupe_is_duplicate(&d, 5U, 400U));
}

static void test_dedupe_expire_and_wrap(void)
{
    xz_dedupe_t d;
    XZ_CHECK_EQ(xz_dedupe_init(&d, 1000U), XZ_OK);
    xz_dedupe_record(&d, 9U, UINT32_MAX - 255U); /* 0xFFFFFF00 */
    XZ_CHECK(xz_dedupe_is_duplicate(&d, 9U, 16U));          /* 272 ms later, across wrap */
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 9U, 800U));        /* 1056 ms later */
    xz_dedupe_expire(&d, 16U);
    XZ_CHECK(d.used[0]);
    xz_dedupe_expire(&d, 800U);
    XZ_CHECK(!d.used[0]);
}

static void test_dedupe_capacity_recycles_oldest(void)
{
    xz_dedupe_t d;
    XZ_CHECK_EQ(xz_dedupe_init(&d, 100000U), XZ_OK);
    for (uint16_t id = 0U; id < XZ_DEDUPE_CAPACITY + 1U; ++id) {
        xz_dedupe_record(&d, id, 1000U + id);
    }
    XZ_CHECK(!xz_dedupe_is_duplicate(&d, 0U, 2000U)); /* oldest evicted */
    for (uint16_t id = 1U; id <= XZ_DEDUPE_CAPACITY; ++id) {
        XZ_CHECK(xz_dedupe_is_duplicate(&d, id, 2000U));
    }
}

/* ---- Reply records ----------------------------------------------------------- */

static xz_reply_header_t make_header(void)
{
    const xz_reply_header_t hdr = {
        .record_seq = 0x01020304U,
        .timestamp_ms = 0x11223344U,
        .command_seq = 5U,
        .home_epoch = 2U,
        .status_bits = XZ_DIAG_SUCCESS | XZ_DIAG_NOT_HOMED,
        .command = {.command_type = XZ_CMD_PICK, .obj_id = 0xABCDU, .class_id = 2U,
                    .x_01mm = -1234, .y_01mm = 4321, .angle_01deg = 3599U, .corr_01deg = -1800},
        .config_id = 9U,
    };
    return hdr;
}

/* Common envelope checks: preamble, version, type, length, CRC16 and CRLF tail. */
static void verify_record(const uint8_t *r, size_t len, size_t expect_len, uint8_t type,
                          size_t payload_len)
{
    XZ_CHECK_EQ(len, expect_len);
    XZ_CHECK_EQ(r[0], 0xD3);
    XZ_CHECK_EQ(r[1], 0x7E);
    XZ_CHECK_EQ(r[2], XZ_REPLY_VERSION);
    XZ_CHECK_EQ(r[3], type);
    XZ_CHECK_EQ(le16(&r[4]), payload_len);
    XZ_CHECK_EQ(r[len - 2U], 0x0D);
    XZ_CHECK_EQ(r[len - 1U], 0x0A);
    XZ_CHECK_EQ(le16(&r[len - 4U]), ref_crc(&r[2], len - 6U)); /* over [2, 40 + payload) */
    XZ_CHECK_EQ(xz_crc16_ccitt(&r[2], len - 6U), le16(&r[len - 4U]));
}

static void verify_header(const uint8_t *r, const xz_reply_header_t *h, uint8_t phase_count)
{
    XZ_CHECK_EQ(le32(&r[6]), h->record_seq);
    XZ_CHECK_EQ(le32(&r[10]), h->timestamp_ms);
    XZ_CHECK_EQ(le32(&r[14]), h->command_seq);
    XZ_CHECK_EQ(le32(&r[18]), h->home_epoch);
    XZ_CHECK_EQ(le32(&r[22]), h->status_bits);
    XZ_CHECK_EQ(le16(&r[26]), h->command.obj_id);
    XZ_CHECK_EQ(r[28], h->command.class_id);
    XZ_CHECK_EQ(r[29], h->command.command_type);
    XZ_CHECK_EQ((int16_t)le16(&r[30]), h->command.x_01mm);
    XZ_CHECK_EQ((int16_t)le16(&r[32]), h->command.y_01mm);
    XZ_CHECK_EQ(le16(&r[34]), h->command.angle_01deg);
    XZ_CHECK_EQ((int16_t)le16(&r[36]), h->command.corr_01deg);
    XZ_CHECK_EQ(r[38], phase_count);
    XZ_CHECK_EQ(r[39], h->config_id);
}

static void test_status_record(void)
{
    const xz_reply_header_t hdr = make_header();
    xz_diag_status_t st;
    uint8_t buf[XZ_REPLY_MAX_LEN + 8U];
    size_t len = 0U;
    (void)memset(&st, 0, sizeof(st));
    (void)memset(buf, 0xEE, sizeof(buf));
    st.state = 4U;
    st.command_queue_depth = 1U;
    st.homed_mask = 3U;
    st.rx_crc_errors = 0xAABBCCDDU;
    st.rejected_commands = 7U;
    st.x_position_steps = -64;
    st.z_health_age_ms = 0x1234U;

    XZ_CHECK_EQ(xz_proto_encode_status(&hdr, &st, buf, sizeof(buf), &len), XZ_OK);
    verify_record(buf, len, 116U, XZ_REPLY_STATUS, XZ_REPLY_STATUS_PAYLOAD_LEN);
    verify_header(buf, &hdr, 0U);
    XZ_CHECK_EQ(buf[40], 4);
    XZ_CHECK_EQ(buf[41], 1);
    XZ_CHECK_EQ(buf[43], 3);
    XZ_CHECK_EQ(le32(&buf[44]), 0xAABBCCDDU);
    XZ_CHECK_EQ(le32(&buf[56]), 7U);
    XZ_CHECK_EQ((int32_t)le32(&buf[72]), -64);
    XZ_CHECK_EQ(le16(&buf[110]), 0x1234U);
    XZ_CHECK_EQ(buf[len], 0xEE); /* no write past the record */

    size_t unchanged = 12345U;
    XZ_CHECK_EQ(xz_proto_encode_status(&hdr, &st, buf, 115U, &unchanged), XZ_ERR_BUFFER);
    XZ_CHECK_EQ(unchanged, 12345U);
    XZ_CHECK_EQ(xz_proto_encode_status(NULL, &st, buf, sizeof(buf), &len), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_proto_encode_status(&hdr, NULL, buf, sizeof(buf), &len), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_proto_encode_status(&hdr, &st, NULL, sizeof(buf), &len), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_proto_encode_status(&hdr, &st, buf, sizeof(buf), NULL), XZ_ERR_NULL);
}

static void test_home_result_record(void)
{
    const xz_reply_header_t hdr = make_header();
    xz_diag_home_t home[XZ_REPLY_HOME_AXES];
    uint8_t buf[XZ_REPLY_MAX_LEN + 8U];
    size_t len = 0U;
    (void)memset(home, 0, sizeof(home));
    (void)memset(buf, 0xEE, sizeof(buf));
    home[0].axis = 0U;
    home[0].result = XZ_HOME_RESULT_OK;
    home[0].home_offset_counts = -2;
    home[1].axis = 1U;
    home[1].result = XZ_HOME_RESULT_FAILED;
    home[1].agc = 0x80U;

    XZ_CHECK_EQ(xz_proto_encode_home_result(&hdr, home, buf, sizeof(buf), &len), XZ_OK);
    verify_record(buf, len, 124U, XZ_REPLY_HOME_RESULT,
                  (size_t)XZ_REPLY_HOME_AXES * (size_t)XZ_REPLY_HOME_AXIS_LEN);
    verify_header(buf, &hdr, 0U);
    XZ_CHECK_EQ(buf[40], 0);
    XZ_CHECK_EQ(buf[41], XZ_HOME_RESULT_OK);
    XZ_CHECK_EQ(buf[42], 0); /* reserved byte stays zero */
    XZ_CHECK_EQ((int32_t)le32(&buf[40 + 24]), -2);
    XZ_CHECK_EQ(buf[80], 1);
    XZ_CHECK_EQ(buf[81], XZ_HOME_RESULT_FAILED);
    XZ_CHECK_EQ(buf[80 + 39], 0x80);
    XZ_CHECK_EQ(buf[len], 0xEE);

    XZ_CHECK_EQ(xz_proto_encode_home_result(&hdr, home, buf, 123U, &len), XZ_ERR_BUFFER);
    XZ_CHECK_EQ(xz_proto_encode_home_result(&hdr, NULL, buf, sizeof(buf), &len), XZ_ERR_NULL);
}

static void test_command_result_record(void)
{
    const xz_reply_header_t hdr = make_header();
    xz_diag_phase_t ph[XZ_REPLY_PHASES];
    uint8_t buf[XZ_REPLY_MAX_LEN + 8U];
    size_t len = 0U;
    (void)memset(ph, 0, sizeof(ph));
    (void)memset(buf, 0xEE, sizeof(buf));
    ph[0].axis = 0U;
    ph[0].phase = 1U;
    ph[0].axis_flags = XZ_PH_BEGUN | XZ_PH_COMPLETE;
    ph[1].requested_target_01mm = -5;
    ph[2].health_end_age_ms = 0xBEEFU;

    XZ_CHECK_EQ(xz_proto_encode_command_result(&hdr, 3U, ph, buf, sizeof(buf), &len), XZ_OK);
    verify_record(buf, len, 356U, XZ_REPLY_COMMAND_RESULT,
                  (size_t)XZ_REPLY_PHASES * (size_t)XZ_REPLY_PHASE_LEN);
    verify_header(buf, &hdr, 3U);
    XZ_CHECK_EQ(buf[41], 1);
    XZ_CHECK_EQ(le16(&buf[42]), XZ_PH_BEGUN | XZ_PH_COMPLETE);
    XZ_CHECK_EQ((int32_t)le32(&buf[40 + 104 + 4]), -5);
    XZ_CHECK_EQ(le16(&buf[40 + 208 + 102]), 0xBEEFU);
    XZ_CHECK_EQ(buf[len], 0xEE);

    XZ_CHECK_EQ(xz_proto_encode_command_result(&hdr, 4U, ph, buf, sizeof(buf), &len), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_proto_encode_command_result(&hdr, 3U, ph, buf, 355U, &len), XZ_ERR_BUFFER);
    XZ_CHECK_EQ(xz_proto_encode_command_result(&hdr, 3U, NULL, buf, sizeof(buf), &len), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_proto_encode_command_result(&hdr, 0U, ph, buf, sizeof(buf), &len), XZ_OK);
    XZ_CHECK_EQ(buf[38], 0);
    verify_record(buf, len, 356U, XZ_REPLY_COMMAND_RESULT,
                  (size_t)XZ_REPLY_PHASES * (size_t)XZ_REPLY_PHASE_LEN);
}

static void test_record_crc_detects_corruption(void)
{
    const xz_reply_header_t hdr = make_header();
    xz_diag_status_t st;
    uint8_t buf[XZ_REPLY_STATUS_LEN];
    size_t len = 0U;
    (void)memset(&st, 0, sizeof(st));
    XZ_CHECK_EQ(xz_proto_encode_status(&hdr, &st, buf, sizeof(buf), &len), XZ_OK);
    buf[50] = (uint8_t)(buf[50] ^ 0x01U);
    XZ_CHECK(le16(&buf[len - 4U]) != ref_crc(&buf[2], len - 6U));
}

int main(void)
{
    XZ_RUN(test_crc16_known_vectors);
    XZ_RUN(test_encode_layout_is_exact);
    XZ_RUN(test_valid_commands_round_trip);
    XZ_RUN(test_field_boundaries_accepted);
    XZ_RUN(test_bad_crc_rejected_then_parser_recovers);
    XZ_RUN(test_golden_vector_and_legacy_crc_rejected);
    XZ_RUN(test_bad_tail_rejected);
    XZ_RUN(test_out_of_range_fields_rejected_despite_valid_crc);
    XZ_RUN(test_cmd_valid_and_encoder_agree);
    XZ_RUN(test_interbyte_timeout_resync);
    XZ_RUN(test_interbyte_timeout_is_measured_between_bytes);
    XZ_RUN(test_tick_expires_stale_partial_frame);
    XZ_RUN(test_parser_timestamp_wraparound);
    XZ_RUN(test_garbage_and_overlapping_preambles);
    XZ_RUN(test_resync_on_frame_embedded_in_rejected_candidate);
    XZ_RUN(test_parser_init_and_null_guards);
    XZ_RUN(test_dedupe_window);
    XZ_RUN(test_dedupe_disabled_and_null);
    XZ_RUN(test_dedupe_forget_allows_retry);
    XZ_RUN(test_dedupe_expire_and_wrap);
    XZ_RUN(test_dedupe_capacity_recycles_oldest);
    XZ_RUN(test_status_record);
    XZ_RUN(test_home_result_record);
    XZ_RUN(test_command_result_record);
    XZ_RUN(test_record_crc_detects_corruption);
    return xz_test_finish("xz_protocol");
}
