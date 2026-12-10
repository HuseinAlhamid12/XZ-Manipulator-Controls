#ifndef XZ_PROTOCOL_H
#define XZ_PROTOCOL_H

/*
 * Wire protocol shared with VisionSystem and packages/motion_diagnostics.
 *
 * Host -> STM32: 18-byte command frame (all multi-byte fields little-endian)
 *   [0..1]  AA 55
 *   [2]     command_type 1=PICK 2=STATUS 3=ABORT 4=HOME
 *   [3..4]  obj_id        u16
 *   [5]     class_id      u8   0..2
 *   [6..7]  x_01mm        i16
 *   [8..9]  y_01mm        i16
 *   [10..11] angle_01deg  u16  0..3599
 *   [12..13] corr_01deg   i16  -1800..1800
 *   [14..15] crc16        CRC-16/CCITT-FALSE over bytes 0..13 (incl. preamble)
 *   [16..17] 0D 0A
 *
 * STM32 -> Host: diagnostic record v1, byte-identical to motion_diagnostics
 * diag_record_pack(): D3 7E, 38-byte header, payload, CRC-16/CCITT-FALSE over
 * bytes [2, 40 + payload), 0D 0A. Payload layouts are the X-macro lists below,
 * copied field-for-field from diag_record_fields.h.
 */

#include "xz_types.h"

/* ---- CRC ------------------------------------------------------------------ */

#define XZ_CRC16_INIT 0xFFFFU
#define XZ_CRC16_POLY 0x1021U

/** CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout). */
uint16_t xz_crc16_ccitt(const uint8_t *data, size_t len);
/** Extend a CRC-16/CCITT-FALSE by one byte. */
uint16_t xz_crc16_ccitt_update(uint16_t crc, uint8_t byte);

/* ---- Host command frame --------------------------------------------------- */

#define XZ_FRAME_SIZE        18U
#define XZ_FRAME_SOF0        0xAAU
#define XZ_FRAME_SOF1        0x55U
#define XZ_FRAME_EOF0        0x0DU
#define XZ_FRAME_EOF1        0x0AU
#define XZ_FRAME_CRC_SPAN    14U

#define XZ_CMD_PICK          1U
#define XZ_CMD_STATUS        2U
#define XZ_CMD_ABORT         3U
#define XZ_CMD_HOME          4U

#define XZ_FRAME_CLASS_MAX   2U
#define XZ_FRAME_ANGLE_LIMIT 3600U  /* exclusive */
#define XZ_FRAME_CORR_MIN    (-1800)
#define XZ_FRAME_CORR_MAX    1800

/** Decoded, fully validated host command. */
typedef struct {
    uint8_t command_type;
    uint16_t obj_id;
    uint8_t class_id;
    int16_t x_01mm;
    int16_t y_01mm;
    uint16_t angle_01deg;
    int16_t corr_01deg;
} xz_cmd_t;

typedef enum {
    XZ_PROTO_NONE = 0,      /**< Byte consumed, no complete frame yet. */
    XZ_PROTO_FRAME_OK,      /**< *out holds a validated command. */
    XZ_PROTO_CRC_ERR,       /**< Framed candidate with CRC mismatch. */
    XZ_PROTO_FORMAT_ERR     /**< Bad tail or out-of-range field. */
} xz_proto_result_t;

/**
 * Streaming 18-byte frame parser. A partial candidate older than
 * timeout_ms (measured between bytes) is discarded, so a truncated frame can
 * never wedge reception. On CRC/format errors the parser resynchronizes on the
 * next AA 55 inside the rejected candidate.
 */
typedef struct {
    uint8_t buf[XZ_FRAME_SIZE];
    uint8_t used;
    uint32_t timeout_ms;
    uint32_t last_byte_ms;
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t format_errors;
    uint32_t timeout_resets;
    uint32_t resyncs;
} xz_proto_parser_t;

/** Reset parser and counters; timeout_ms must be nonzero. */
XZ_NODISCARD xz_err_t xz_proto_parser_init(xz_proto_parser_t *p, uint32_t timeout_ms);
/** Feed one received byte. *out is written only on XZ_PROTO_FRAME_OK. */
XZ_NODISCARD xz_proto_result_t xz_proto_parser_feed(xz_proto_parser_t *p, uint8_t byte,
                                                    uint32_t now_ms, xz_cmd_t *out);
/** Expire a stale partial frame; call periodically from the main loop. */
void xz_proto_parser_tick(xz_proto_parser_t *p, uint32_t now_ms);

/** Range-check a command exactly as the parser does. */
bool xz_proto_cmd_valid(const xz_cmd_t *cmd);
/** Encode a valid command frame (host side / tests). */
XZ_NODISCARD xz_err_t xz_proto_encode_command(const xz_cmd_t *cmd, uint8_t out[XZ_FRAME_SIZE]);

/* ---- Duplicate PICK obj_id suppression ----------------------------------- */

#define XZ_DEDUPE_CAPACITY 16U
_Static_assert((XZ_DEDUPE_CAPACITY & (XZ_DEDUPE_CAPACITY - 1U)) == 0U,
               "dedupe capacity must be a power of two");

/**
 * Remembers obj_ids of ACCEPTED picks for window_ms (oldest entry recycled when
 * full). window_ms == 0 disables suppression.
 */
typedef struct {
    uint16_t obj_id[XZ_DEDUPE_CAPACITY];
    uint32_t accepted_ms[XZ_DEDUPE_CAPACITY];
    bool used[XZ_DEDUPE_CAPACITY];
    uint32_t next;
    uint32_t window_ms;
    uint32_t suppressed;
} xz_dedupe_t;

XZ_NODISCARD xz_err_t xz_dedupe_init(xz_dedupe_t *d, uint32_t window_ms);
/** True (and counted) when obj_id was accepted within the window. */
XZ_NODISCARD bool xz_dedupe_is_duplicate(xz_dedupe_t *d, uint16_t obj_id, uint32_t now_ms);
/** Remember an accepted obj_id. */
void xz_dedupe_record(xz_dedupe_t *d, uint16_t obj_id, uint32_t now_ms);
/** Forget obj_id (cancelled pick that never moved) so a retry is not suppressed. */
void xz_dedupe_forget(xz_dedupe_t *d, uint16_t obj_id);
/** Drop expired entries; call every main-loop cycle (keeps ages wrap-safe). */
void xz_dedupe_expire(xz_dedupe_t *d, uint32_t now_ms);

/* ---- Diagnostic reply records (D3 7E, version 1) ------------------------- */

#define XZ_REPLY_SOF0                0xD3U
#define XZ_REPLY_SOF1                0x7EU
#define XZ_REPLY_VERSION             1U
#define XZ_REPLY_COMMAND_RESULT      0x81U
#define XZ_REPLY_HOME_RESULT         0x82U
#define XZ_REPLY_STATUS              0x83U
#define XZ_REPLY_HEADER_LEN          40U
#define XZ_REPLY_TRAILER_LEN         4U
#define XZ_REPLY_PHASE_LEN           104U
#define XZ_REPLY_PHASES              3U
#define XZ_REPLY_HOME_AXIS_LEN       40U
#define XZ_REPLY_HOME_AXES           2U
#define XZ_REPLY_STATUS_PAYLOAD_LEN  72U
#define XZ_REPLY_COMMAND_PAYLOAD_LEN (XZ_REPLY_PHASES * XZ_REPLY_PHASE_LEN)
#define XZ_REPLY_HOME_PAYLOAD_LEN    (XZ_REPLY_HOME_AXES * XZ_REPLY_HOME_AXIS_LEN)
#define XZ_REPLY_COMMAND_RESULT_LEN  (XZ_REPLY_HEADER_LEN + XZ_REPLY_COMMAND_PAYLOAD_LEN + XZ_REPLY_TRAILER_LEN)
#define XZ_REPLY_HOME_RESULT_LEN     (XZ_REPLY_HEADER_LEN + XZ_REPLY_HOME_PAYLOAD_LEN + XZ_REPLY_TRAILER_LEN)
#define XZ_REPLY_STATUS_LEN          (XZ_REPLY_HEADER_LEN + XZ_REPLY_STATUS_PAYLOAD_LEN + XZ_REPLY_TRAILER_LEN)
#define XZ_REPLY_MAX_LEN             XZ_REPLY_COMMAND_RESULT_LEN

_Static_assert(XZ_REPLY_COMMAND_RESULT_LEN == 356U, "COMMAND_RESULT must be 356 bytes");
_Static_assert(XZ_REPLY_HOME_RESULT_LEN == 124U, "HOME_RESULT must be 124 bytes");
_Static_assert(XZ_REPLY_STATUS_LEN == 116U, "STATUS must be 116 bytes");

/* Status bits: identical values to motion_diagnostics DIAG_* / host StatusBits. */
#define XZ_DIAG_SUCCESS             (UINT32_C(1) << 0U)
#define XZ_DIAG_ABORTED             (UINT32_C(1) << 1U)
#define XZ_DIAG_CANCELLED           (UINT32_C(1) << 2U)
#define XZ_DIAG_REJECTED            (UINT32_C(1) << 3U)
#define XZ_DIAG_CLAMPED             (UINT32_C(1) << 4U)
#define XZ_DIAG_NOT_HOMED           (UINT32_C(1) << 5U)
#define XZ_DIAG_DRIVER_FAULT        (UINT32_C(1) << 6U)
#define XZ_DIAG_ENCODER_INVALID     (UINT32_C(1) << 7U)
#define XZ_DIAG_SAMPLE_OVERRUN      (UINT32_C(1) << 8U)
#define XZ_DIAG_STEP_TIMING_FAULT   (UINT32_C(1) << 9U)
#define XZ_DIAG_MSCNT_MISMATCH      (UINT32_C(1) << 10U)
#define XZ_DIAG_MSCNT_UNQUALIFIED   (UINT32_C(1) << 11U)
#define XZ_DIAG_RX_OVERFLOW         (UINT32_C(1) << 12U)
#define XZ_DIAG_TX_BACKPRESSURE     (UINT32_C(1) << 13U)
#define XZ_DIAG_HOME_FAILED         (UINT32_C(1) << 14U)
#define XZ_DIAG_LIMIT_FAULT         (UINT32_C(1) << 15U)
#define XZ_DIAG_CONFIG_INVALID      (UINT32_C(1) << 16U)
#define XZ_DIAG_POSITION_UNCERTAIN  (UINT32_C(1) << 17U)

/* Per-phase axis_flags: identical values to motion_diagnostics PH_*. */
#define XZ_PH_BEGUN        (1U << 0U)
#define XZ_PH_COMPLETE     (1U << 1U)
#define XZ_PH_START_ENC    (1U << 2U)
#define XZ_PH_END_ENC      (1U << 3U)
#define XZ_PH_CONTINUOUS   (1U << 4U)
#define XZ_PH_HOME         (1U << 5U)
#define XZ_PH_START_MSCNT  (1U << 6U)
#define XZ_PH_END_MSCNT    (1U << 7U)
#define XZ_PH_CLAMPED      (1U << 8U)
#define XZ_PH_OVERRUN      (1U << 9U)
#define XZ_PH_MAGNET       (1U << 10U)
#define XZ_PH_I2C          (1U << 11U)
#define XZ_PH_ENC_NEG      (1U << 12U)
#define XZ_PH_MSCNT_NEG    (1U << 13U)
#define XZ_PH_CONVERSION   (1U << 14U)

/* HOME_RESULT per-axis result codes (motion_diagnostics homing.c). */
#define XZ_HOME_RESULT_NONE     0U
#define XZ_HOME_RESULT_OK       1U
#define XZ_HOME_RESULT_ABORTED  4U
#define XZ_HOME_RESULT_FAILED   5U

/* Field lists: F(wire_type, name, payload_offset), verbatim diag_record_fields.h. */
#define XZ_DIAG_PHASE_FIELDS(F) \
    F(u8, axis, 0) F(u8, phase, 1) F(u16, axis_flags, 2) \
    F(i32, requested_target_01mm, 4) F(i32, applied_target_01mm, 8) \
    F(i32, start_position_steps, 12) F(i32, target_position_steps, 16) \
    F(i32, commanded_delta_steps, 20) F(i32, emitted_delta_steps, 24) \
    F(u32, emitted_edge_count, 28) F(u32, step_angle_udeg, 32) F(i32, quant_residual_nm, 36) \
    F(u16, mscnt_start, 40) F(u16, mscnt_end, 42) F(u16, mscnt_expected, 44) F(u16, mscnt_observed, 46) \
    F(u8, mscnt_check, 48) F(u8, driver_mode, 49) F(u16, raw_start, 50) F(u16, raw_end, 52) \
    F(u8, as_status_start, 54) F(u8, as_status_end, 55) F(u8, agc_start, 56) F(u8, agc_end, 57) \
    F(u16, as_conf, 58) F(i32, unwrap_start, 60) F(i32, unwrap_end, 64) F(i32, unwrap_delta, 68) \
    F(i32, shaft_delta_001deg, 72) F(i32, displacement_um, 76) F(i32, home_offset_counts, 80) \
    F(u32, move_duration_us, 84) F(u32, max_sample_gap_us, 88) \
    F(u32, raw_start_timestamp_us, 92) F(u32, raw_end_timestamp_us, 96) \
    F(u16, health_start_age_ms, 100) F(u16, health_end_age_ms, 102)

/* Byte 2 of each home axis block is reserved (always zero on the wire). */
#define XZ_DIAG_HOME_FIELDS(F) \
    F(u8, axis, 0) F(u8, result, 1) F(u8, sg_threshold, 3) F(i32, seek_emitted_steps, 4) \
    F(u32, backoff_steps, 8) F(i32, latch_emitted_steps, 12) F(u16, sg_baseline, 16) \
    F(u16, sg_trigger, 18) F(u16, mscnt_zero, 20) F(u16, raw_zero, 22) \
    F(i32, home_offset_counts, 24) F(i32, home_emitted_origin_steps, 28) \
    F(u32, home_duration_us, 32) F(u16, axis_flags, 36) F(u8, as_status, 38) F(u8, agc, 39)

#define XZ_DIAG_STATUS_FIELDS(F) \
    F(u8, state, 0) F(u8, command_queue_depth, 1) F(u8, tx_queue_depth, 2) F(u8, homed_mask, 3) \
    F(u32, rx_crc_errors, 4) F(u32, rx_format_errors, 8) F(u32, rx_overflows, 12) \
    F(u32, rejected_commands, 16) F(u32, tx_record_drops, 20) \
    F(u32, x_drv_status, 24) F(u32, z_drv_status, 28) \
    F(i32, x_position_steps, 32) F(i32, z_position_steps, 36) \
    F(i32, x_unwrap_counts, 40) F(i32, z_unwrap_counts, 44) \
    F(u32, x_max_sample_gap_us, 48) F(u32, z_max_sample_gap_us, 52) \
    F(u8, x_as_status, 56) F(u8, z_as_status, 57) F(u8, x_agc, 58) F(u8, z_agc, 59) \
    F(i32, x_home_offset_counts, 60) F(i32, z_home_offset_counts, 64) \
    F(u16, x_health_age_ms, 68) F(u16, z_health_age_ms, 70)

typedef uint8_t xz_wire_u8;
typedef uint16_t xz_wire_u16;
typedef uint32_t xz_wire_u32;
typedef int32_t xz_wire_i32;

#define XZ_WIRE_SIZE_u8  1U
#define XZ_WIRE_SIZE_u16 2U
#define XZ_WIRE_SIZE_u32 4U
#define XZ_WIRE_SIZE_i32 4U

#define XZ_DIAG_DECLARE_FIELD(t, n, o) xz_wire_##t n;
typedef struct { XZ_DIAG_PHASE_FIELDS(XZ_DIAG_DECLARE_FIELD) } xz_diag_phase_t;
typedef struct { XZ_DIAG_HOME_FIELDS(XZ_DIAG_DECLARE_FIELD) } xz_diag_home_t;
typedef struct { XZ_DIAG_STATUS_FIELDS(XZ_DIAG_DECLARE_FIELD) } xz_diag_status_t;
#undef XZ_DIAG_DECLARE_FIELD

/* Each list must exactly tile its payload (home axis has one reserved byte). */
#define XZ_DIAG_SUM_FIELD(t, n, o) + XZ_WIRE_SIZE_##t /* NOLINT(bugprone-macro-parentheses) */
_Static_assert((0U XZ_DIAG_PHASE_FIELDS(XZ_DIAG_SUM_FIELD)) == XZ_REPLY_PHASE_LEN,
               "phase field list must cover 104 bytes");
_Static_assert((1U XZ_DIAG_HOME_FIELDS(XZ_DIAG_SUM_FIELD)) == XZ_REPLY_HOME_AXIS_LEN,
               "home field list plus reserved byte must cover 40 bytes");
_Static_assert((0U XZ_DIAG_STATUS_FIELDS(XZ_DIAG_SUM_FIELD)) == XZ_REPLY_STATUS_PAYLOAD_LEN,
               "status field list must cover 72 bytes");
#undef XZ_DIAG_SUM_FIELD

/** Common record header; command is all-zero for unsolicited records. */
typedef struct {
    uint32_t record_seq;
    uint32_t timestamp_ms;
    uint32_t command_seq;
    uint32_t home_epoch;
    uint32_t status_bits;
    xz_cmd_t command;
    uint8_t config_id;
} xz_reply_header_t;

/** Encode a 116-byte STATUS (0x83) record into out[capacity]. */
XZ_NODISCARD xz_err_t xz_proto_encode_status(const xz_reply_header_t *hdr,
                                             const xz_diag_status_t *status,
                                             uint8_t *out, size_t capacity, size_t *out_len);
/** Encode a 124-byte HOME_RESULT (0x82) record (home[0]=X, home[1]=Z). */
XZ_NODISCARD xz_err_t xz_proto_encode_home_result(const xz_reply_header_t *hdr,
                                                  const xz_diag_home_t home[XZ_REPLY_HOME_AXES],
                                                  uint8_t *out, size_t capacity, size_t *out_len);
/** Encode a 356-byte COMMAND_RESULT (0x81) record; phase_count <= 3. */
XZ_NODISCARD xz_err_t xz_proto_encode_command_result(const xz_reply_header_t *hdr,
                                                     uint8_t phase_count,
                                                     const xz_diag_phase_t phases[XZ_REPLY_PHASES],
                                                     uint8_t *out, size_t capacity, size_t *out_len);

#endif /* XZ_PROTOCOL_H */
