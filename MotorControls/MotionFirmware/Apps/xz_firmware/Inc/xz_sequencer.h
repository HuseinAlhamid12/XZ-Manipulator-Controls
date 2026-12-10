#ifndef XZ_SEQUENCER_H
#define XZ_SEQUENCER_H

/*
 * HAL-agnostic pick-and-place sequencer.
 *
 * Every hardware effect goes through xz_seq_ops_t, so the complete FSM runs on
 * the host. All xz_seq_* functions must be called from the main superloop only.
 *
 * Safety invariants enforced here:
 *   - PLC Ready (FAN0/PA8) is driven true ONLY in XZ_STATE_READY while homed,
 *     unfaulted, outside E-Stop and with no command executing.
 *   - E-Stop, axis fault, vacuum max-ON timeout, motion/homing timeout and
 *     ABORT immediately call abort_all_axes(), set_vacuum(false) and
 *     set_plc_ready(false); the fault latches (homing is invalidated) until an
 *     accepted HOME command with healthy hardware clears it.
 *   - PICK is rejected (COMMAND_RESULT with DIAG_REJECTED) when unhomed,
 *     faulted, busy, out of soft limits, duplicated, or when the configuration
 *     is invalid or bounds_confirmed is false.
 *   - X and R only move with Z at safe_z; dry_run never energizes the vacuum
 *     and never descends below safe_z.
 *
 * Reply mapping (host correlation contract):
 *   PICK -> 0x81 COMMAND_RESULT, HOME -> 0x82 HOME_RESULT (0x83 STATUS with
 *   DIAG_REJECTED when refused), STATUS and ABORT -> 0x83 STATUS.
 */

#include "xz_config.h"
#include "xz_protocol.h"
#include "xz_safety_io.h"

typedef enum {
    XZ_STATE_BOOT = 0,
    XZ_STATE_UNHOMED,
    XZ_STATE_HOMING_Z,
    XZ_STATE_HOMING_X,
    XZ_STATE_READY,
    XZ_STATE_WAIT_PLC,
    XZ_STATE_MOVE_X_PICK,
    XZ_STATE_MOVE_Z_PICK_DOWN,
    XZ_STATE_VACUUM_GRIP,
    XZ_STATE_MOVE_Z_PICK_UP,
    XZ_STATE_ROTATE_R,
    XZ_STATE_MOVE_X_PLACE,
    XZ_STATE_MOVE_Z_PLACE_DOWN,
    XZ_STATE_VACUUM_RELEASE,
    XZ_STATE_MOVE_Z_PLACE_UP,
    XZ_STATE_RETURN_STANDBY,
    XZ_STATE_FAULT,
    XZ_STATE_ESTOP
} xz_state_t;

#define XZ_STATE_COUNT 18U

/** homed_mask bits in STATUS records (host requires 0x3 for ready). */
#define XZ_HOMED_X    (1U << 0U)
#define XZ_HOMED_Z    (1U << 1U)
#define XZ_HOMED_ALL  (XZ_HOMED_X | XZ_HOMED_Z)

/** Rounded microstep angle for 25600 usteps/rev (360e6 / 25600 = 14062.5). */
#define XZ_STEP_ANGLE_UDEG 14063U

/**
 * Hardware vtable. Every member except fill_status_hw is mandatory.
 * Contract: after start_home_* / move_* return XZ_OK, axis_busy() reports
 * true for that axis until the motion has fully completed (a zero-length move
 * may complete immediately). axis_fault() reports driver faults and failed
 * homing. abort_all_axes() stops all step generation immediately.
 */
typedef struct {
    void *ctx;
    xz_err_t (*start_home_z)(void *ctx);
    xz_err_t (*start_home_x)(void *ctx);
    xz_err_t (*move_x)(void *ctx, int32_t target_steps);   /**< Absolute. */
    xz_err_t (*move_z)(void *ctx, int32_t target_steps);   /**< Absolute. */
    xz_err_t (*move_r)(void *ctx, int32_t delta_steps);    /**< Relative. */
    bool (*axis_busy)(void *ctx, xz_axis_t axis);
    bool (*axis_fault)(void *ctx, xz_axis_t axis);
    void (*abort_all_axes)(void *ctx);
    void (*set_vacuum)(void *ctx, bool on);
    void (*set_plc_ready)(void *ctx, bool ready);
    /** Queue one complete reply record; false if it was dropped. */
    bool (*emit_reply)(void *ctx, const uint8_t *frame, size_t len);
    /** Optional: fill hardware telemetry (positions, driver status, ...). */
    void (*fill_status_hw)(void *ctx, xz_diag_status_t *status);
} xz_seq_ops_t;

/** Motion plan of the accepted PICK (all values validated at acceptance). */
typedef struct {
    int32_t pick_x_01mm;
    int32_t pick_z_01mm;      /**< pick_depth, or safe_z in dry_run. */
    int32_t place_x_01mm;
    int32_t place_z_01mm;     /**< place_z, or safe_z in dry_run. */
    int32_t pick_x_steps;
    int32_t pick_z_steps;
    int32_t place_x_steps;
    int32_t place_z_steps;
    int32_t r_delta_steps;    /**< 0 when no rotation is needed. */
} xz_pick_plan_t;

/** Sequencer context; caller-owned, statically allocated. */
typedef struct {
    const xz_config_t *cfg;
    const xz_seq_ops_t *ops;
    xz_plc_in_t *plc;                   /**< Sampled by the caller; may be NULL if !require_plc_trigger. */
    const xz_proto_parser_t *parser;    /**< Optional RX counters for STATUS. */
    xz_vacuum_t vacuum;
    xz_dedupe_t dedupe;

    xz_state_t state;
    uint32_t state_entry_ms;
    uint32_t move_start_ms;
    uint8_t substep;                    /**< Per-state progress, reset on entry. */
    bool config_ok;
    bool estop_input;
    bool homed;
    uint8_t homed_mask;
    uint32_t faults;                    /**< Latched XZ_DIAG_* fault bits. */

    bool pick_active;
    xz_cmd_t pick_cmd;
    uint32_t pick_seq;
    xz_pick_plan_t plan;
    uint16_t phase_flags[XZ_REPLY_PHASES];

    bool home_active;
    xz_cmd_t home_cmd;
    uint32_t home_seq;
    uint8_t home_result[XZ_REPLY_HOME_AXES];

    int32_t r_offset_steps;             /**< Net R rotation since homing (unwound at standby). */
    int32_t safe_z_steps;               /**< Precomputed from cfg at init. */
    int32_t standby_x_steps;            /**< Precomputed from cfg at init. */
    uint32_t now_ms;
    uint32_t command_seq;
    uint32_t record_seq;
    uint32_t home_epoch;
    uint32_t rejected_commands;
    uint32_t tx_record_drops;

    uint8_t tx_buf[XZ_REPLY_MAX_LEN];
} xz_seq_t;

/**
 * Bind and reset the sequencer into XZ_STATE_BOOT with safe outputs.
 * Returns XZ_ERR_NULL when any mandatory pointer/op is missing (sequencer
 * unusable). An invalid configuration is NOT an init error: it latches
 * DIAG_CONFIG_INVALID, the FSM parks in FAULT, and every command is refused.
 */
XZ_NODISCARD xz_err_t xz_seq_init(xz_seq_t *s, const xz_config_t *cfg, const xz_seq_ops_t *ops,
                                  xz_plc_in_t *plc, const xz_proto_parser_t *parser,
                                  uint32_t now_ms);
/** Advance the FSM; call every main-loop cycle (>= 1 kHz recommended). */
void xz_seq_step(xz_seq_t *s, uint32_t now_ms, bool estop_active);
/**
 * Handle one validated host command. Every command eventually receives exactly
 * one reply: STATUS/ABORT/HOME-refusal/PICK-refusal immediately, an accepted
 * PICK or HOME when it terminates (success, cancel, or fault).
 */
void xz_seq_submit(xz_seq_t *s, const xz_cmd_t *cmd, uint32_t now_ms);
/** Emit an unsolicited STATUS record (command_seq 0). */
void xz_seq_emit_status(xz_seq_t *s, uint32_t now_ms);

xz_state_t xz_seq_state(const xz_seq_t *s);
bool xz_seq_is_homed(const xz_seq_t *s);
uint32_t xz_seq_faults(const xz_seq_t *s);
/** The PLC Ready level the sequencer is currently driving. */
bool xz_seq_plc_ready(const xz_seq_t *s);

#endif /* XZ_SEQUENCER_H */
