#include "test_util.h"

#include "xz_kinematics.h"
#include "xz_sequencer.h"

/*
 * Host simulation of the hardware behind xz_seq_ops_t. Besides modelling axis
 * motion it enforces the safety invariants on every operation and tick, so a
 * regression in ANY scenario shows up as sim->violations != 0:
 *   - PLC Ready (FAN0) is high only while the sequencer is in READY,
 *   - vacuum is energized only between VACUUM_GRIP and VACUUM_RELEASE,
 *   - X/R move only with Z idle exactly at safe height; Z moves only with X/R idle,
 *   - an axis is never commanded while it is still busy,
 *   - every emitted reply is a well formed D3 7E record with a valid CRC16.
 */

#define SIM_MAX_MOVES   64U
#define SIM_MAX_REPLIES 48U
#define SIM_MAX_TRACE   48U

/* Live (non dry-run) test geometry, in 0.1 mm and the matching microsteps. */
#define PICK_X_01MM      800
#define PICK_X_STEPS     51200   /* 800 * 64   */
#define SAFE_Z_STEPS     16000   /* 50  * 320  */
#define PICK_Z_STEPS     96000   /* 300 * 320  */
#define PLACE_Z_STEPS    64000   /* 200 * 320  */
#define STANDBY_X_STEPS  6400    /* 100 * 64   */
#define PASS_X_STEPS     96000   /* 1500 * 64  */
#define REJECT_X_STEPS   128000  /* 2000 * 64  */

/* STATUS.state wire encoding (motion_diagnostics_design.md): independent of xz_state_t. */
#define WIRE_BOOT    0U
#define WIRE_HOMING  1U
#define WIRE_READY   2U
#define WIRE_MOVING  3U
#define WIRE_ABORTED 4U
#define WIRE_FAULT   5U

typedef struct {
    xz_axis_t axis;
    int32_t value;
    xz_state_t state;
    uint32_t time_ms;
} move_rec_t;

typedef struct {
    uint8_t raw[XZ_REPLY_MAX_LEN];
    size_t len;
} reply_rec_t;

typedef struct {
    xz_config_t cfg;
    xz_plc_in_t plc;
    xz_seq_t seq;
    xz_seq_ops_t ops;

    uint32_t now;
    bool plc_raw;
    bool estop;

    /* Axis model. */
    uint32_t move_ms;
    uint32_t home_ms;
    uint32_t busy_left[XZ_AXIS_COUNT];
    bool busy_forever[XZ_AXIS_COUNT];
    bool fault[XZ_AXIS_COUNT];
    bool apply_relative[XZ_AXIS_COUNT];
    int32_t apply_value[XZ_AXIS_COUNT];
    int32_t pos[XZ_AXIS_COUNT];
    xz_err_t move_err[XZ_AXIS_COUNT]; /* injected move_* failure (XZ_OK = none) */

    /* Output model and call counters. */
    bool vacuum;
    bool plc_ready;
    uint32_t abort_calls;
    uint32_t home_z_calls;
    uint32_t home_x_calls;
    uint32_t home_z_ms;
    uint32_t vac_rise;
    uint32_t vac_fall;
    uint32_t vac_false_calls;
    uint32_t ready_rise;
    uint32_t ready_fall;
    uint32_t ready_false_calls;
    uint32_t vac_rise_ms;
    uint32_t vac_fall_ms;
    xz_state_t vac_rise_state;
    xz_state_t vac_fall_state;
    uint32_t violations;

    move_rec_t moves[SIM_MAX_MOVES];
    uint32_t move_count;
    reply_rec_t replies[SIM_MAX_REPLIES];
    uint32_t reply_count;
    uint32_t bad_frames;
    xz_state_t trace[SIM_MAX_TRACE];
    uint32_t trace_len;
} sim_t;

static sim_t g_sim;

/* ---- byte helpers -------------------------------------------------------------- */

static uint16_t rd16(const uint8_t *b)
{
    return (uint16_t)((uint16_t)b[0] | (uint16_t)((uint16_t)b[1] << 8U));
}

static uint32_t rd32(const uint8_t *b)
{
    return (uint32_t)rd16(b) | ((uint32_t)rd16(&b[2]) << 16U);
}

static uint32_t reply_status(const reply_rec_t *r)
{
    return rd32(&r->raw[22]);
}

static uint8_t reply_type(const reply_rec_t *r)
{
    return r->raw[3];
}

/* ---- ops ------------------------------------------------------------------------ */

static bool sim_busy(const sim_t *s, xz_axis_t axis)
{
    const size_t a = (size_t)axis;
    return s->busy_forever[a] || (s->busy_left[a] > 0U);
}

static void sim_apply_pending(sim_t *s, xz_axis_t axis)
{
    const size_t a = (size_t)axis;
    s->pos[a] = s->apply_relative[a] ? (s->pos[a] + s->apply_value[a]) : s->apply_value[a];
}

/* Start motion of `axis`; completes after `duration` ticks (immediately if zero length). */
static xz_err_t sim_start_motion(sim_t *s, xz_axis_t axis, int32_t value, bool relative,
                                 uint32_t duration)
{
    const size_t a = (size_t)axis;
    if (s->busy_left[a] > 0U) { /* a stuck-axis fault model is set up before the command */
        ++s->violations; /* commanded while still moving */
    }
    s->apply_value[a] = value;
    s->apply_relative[a] = relative;
    const bool zero_length = relative ? (value == 0) : (value == s->pos[a]);
    if (zero_length) {
        s->busy_left[a] = 0U;
        sim_apply_pending(s, axis);
    } else {
        s->busy_left[a] = duration;
    }
    return XZ_OK;
}

static void sim_log_move(sim_t *s, xz_axis_t axis, int32_t value)
{
    if (s->move_count < SIM_MAX_MOVES) {
        s->moves[s->move_count] =
            (move_rec_t){.axis = axis, .value = value, .state = s->seq.state, .time_ms = s->now};
    } else {
        ++s->violations;
    }
    ++s->move_count;
}

static xz_err_t sim_start_home_z(void *ctx)
{
    sim_t *s = (sim_t *)ctx;
    ++s->home_z_calls;
    s->home_z_ms = s->now;
    return sim_start_motion(s, XZ_AXIS_Z, 0, false, s->home_ms);
}

static xz_err_t sim_start_home_x(void *ctx)
{
    sim_t *s = (sim_t *)ctx;
    ++s->home_x_calls;
    return sim_start_motion(s, XZ_AXIS_X, 0, false, s->home_ms);
}

static void sim_check_xr_preconditions(sim_t *s)
{
    const size_t z = (size_t)XZ_AXIS_Z;
    if (sim_busy(s, XZ_AXIS_Z) || (s->pos[z] != SAFE_Z_STEPS)) {
        ++s->violations; /* X/R moved with Z not parked at safe height */
    }
    if (sim_busy(s, XZ_AXIS_X) || sim_busy(s, XZ_AXIS_R)) {
        ++s->violations;
    }
}

static xz_err_t sim_move_x(void *ctx, int32_t target)
{
    sim_t *s = (sim_t *)ctx;
    sim_check_xr_preconditions(s);
    sim_log_move(s, XZ_AXIS_X, target);
    if (s->move_err[(size_t)XZ_AXIS_X] != XZ_OK) {
        return s->move_err[(size_t)XZ_AXIS_X];
    }
    return sim_start_motion(s, XZ_AXIS_X, target, false, s->move_ms);
}

static xz_err_t sim_move_z(void *ctx, int32_t target)
{
    sim_t *s = (sim_t *)ctx;
    if (sim_busy(s, XZ_AXIS_X) || sim_busy(s, XZ_AXIS_R)) {
        ++s->violations;
    }
    sim_log_move(s, XZ_AXIS_Z, target);
    if (s->move_err[(size_t)XZ_AXIS_Z] != XZ_OK) {
        return s->move_err[(size_t)XZ_AXIS_Z];
    }
    return sim_start_motion(s, XZ_AXIS_Z, target, false, s->move_ms);
}

static xz_err_t sim_move_r(void *ctx, int32_t delta)
{
    sim_t *s = (sim_t *)ctx;
    sim_check_xr_preconditions(s);
    sim_log_move(s, XZ_AXIS_R, delta);
    if (s->move_err[(size_t)XZ_AXIS_R] != XZ_OK) {
        return s->move_err[(size_t)XZ_AXIS_R];
    }
    return sim_start_motion(s, XZ_AXIS_R, delta, true, s->move_ms);
}

static bool sim_axis_busy(void *ctx, xz_axis_t axis)
{
    return sim_busy((const sim_t *)ctx, axis);
}

static bool sim_axis_fault(void *ctx, xz_axis_t axis)
{
    return ((const sim_t *)ctx)->fault[(size_t)axis];
}

static void sim_abort_all(void *ctx)
{
    sim_t *s = (sim_t *)ctx;
    ++s->abort_calls;
    for (size_t a = 0U; a < XZ_AXIS_COUNT; ++a) {
        s->busy_left[a] = 0U;
        s->busy_forever[a] = false;
    }
}

static void sim_set_vacuum(void *ctx, bool on)
{
    sim_t *s = (sim_t *)ctx;
    if (!on) {
        ++s->vac_false_calls;
    }
    if (on != s->vacuum) {
        if (on) {
            ++s->vac_rise;
            s->vac_rise_ms = s->now;
            s->vac_rise_state = s->seq.state;
        } else {
            ++s->vac_fall;
            s->vac_fall_ms = s->now;
            s->vac_fall_state = s->seq.state;
        }
        s->vacuum = on;
    }
}

static void sim_set_plc_ready(void *ctx, bool ready)
{
    sim_t *s = (sim_t *)ctx;
    if (!ready) {
        ++s->ready_false_calls;
    }
    if (ready && (s->seq.state != XZ_STATE_READY)) {
        ++s->violations; /* conveyor released while not in READY */
    }
    if (ready != s->plc_ready) {
        if (ready) {
            ++s->ready_rise;
        } else {
            ++s->ready_fall;
        }
        s->plc_ready = ready;
    }
}

static bool sim_emit_reply(void *ctx, const uint8_t *f, size_t len)
{
    sim_t *s = (sim_t *)ctx;
    bool ok = (len >= 44U) && (len <= XZ_REPLY_MAX_LEN) && (f[0] == XZ_REPLY_SOF0)
        && (f[1] == XZ_REPLY_SOF1) && (f[len - 2U] == 0x0DU) && (f[len - 1U] == 0x0AU)
        && (rd16(&f[len - 4U]) == xz_crc16_ccitt(&f[2], len - 6U));
    if (ok) {
        const size_t want = (f[3] == XZ_REPLY_COMMAND_RESULT) ? XZ_REPLY_COMMAND_RESULT_LEN
            : (f[3] == XZ_REPLY_HOME_RESULT)                  ? XZ_REPLY_HOME_RESULT_LEN
            : (f[3] == XZ_REPLY_STATUS)                       ? XZ_REPLY_STATUS_LEN
                                                              : 0U;
        ok = (len == want);
    }
    if (!ok) {
        ++s->bad_frames;
    }
    if (s->reply_count < SIM_MAX_REPLIES) {
        reply_rec_t *r = &s->replies[s->reply_count];
        (void)memcpy(r->raw, f, len);
        r->len = len;
    } else {
        ++s->violations;
    }
    ++s->reply_count;
    return true;
}

/* ---- sim control ----------------------------------------------------------------- */

static xz_config_t live_cfg(void)
{
    xz_config_t cfg;
    XZ_CHECK_EQ(xz_config_set_defaults(&cfg), XZ_OK);
    cfg.bounds_confirmed = true;
    cfg.dry_run = false;
    cfg.require_plc_trigger = true;
    cfg.safe_z_01mm = 50;
    cfg.pick_depth_01mm = 300;
    cfg.place_z_01mm = 200;
    cfg.standby_x_01mm = 100;
    cfg.place_pass_x_01mm = 1500;
    cfg.place_reject_x_01mm = 2000;
    XZ_CHECK_EQ(xz_config_validate(&cfg), XZ_OK);
    return cfg;
}

static void sim_reset(sim_t *s)
{
    (void)memset(s, 0, sizeof(*s));
    s->cfg = live_cfg();
    s->move_ms = 5U;
    s->home_ms = 10U;
}

static void sim_start(sim_t *s)
{
    s->ops = (xz_seq_ops_t){
        .ctx = s,
        .start_home_z = sim_start_home_z,
        .start_home_x = sim_start_home_x,
        .move_x = sim_move_x,
        .move_z = sim_move_z,
        .move_r = sim_move_r,
        .axis_busy = sim_axis_busy,
        .axis_fault = sim_axis_fault,
        .abort_all_axes = sim_abort_all,
        .set_vacuum = sim_set_vacuum,
        .set_plc_ready = sim_set_plc_ready,
        .emit_reply = sim_emit_reply,
        .fill_status_hw = NULL,
    };
    XZ_CHECK_EQ(xz_plc_in_init(&s->plc, s->cfg.plc_debounce_ms, s->cfg.plc_stuck_high_ms, 0U),
                XZ_OK);
    XZ_CHECK_EQ(xz_seq_init(&s->seq, &s->cfg, &s->ops, &s->plc, NULL, 0U), XZ_OK);
}

static bool vacuum_allowed_in(xz_state_t st)
{
    return (st == XZ_STATE_VACUUM_GRIP) || (st == XZ_STATE_MOVE_Z_PICK_UP)
        || (st == XZ_STATE_ROTATE_R) || (st == XZ_STATE_MOVE_X_PLACE)
        || (st == XZ_STATE_MOVE_Z_PLACE_DOWN) || (st == XZ_STATE_VACUUM_RELEASE);
}

static void sim_record_state(sim_t *s)
{
    if ((s->trace_len == 0U) || (s->trace[s->trace_len - 1U] != s->seq.state)) {
        if (s->trace_len < SIM_MAX_TRACE) {
            s->trace[s->trace_len] = s->seq.state;
            ++s->trace_len;
        } else {
            ++s->violations;
        }
    }
}

static void sim_trace_reset(sim_t *s)
{
    s->trace_len = 0U;
    sim_record_state(s);
}

/* Advance 1 ms: PLC sampling, sequencer step, then hardware motion progress. */
static void sim_tick(sim_t *s)
{
    ++s->now;
    xz_plc_in_sample(&s->plc, s->plc_raw, s->now);
    xz_seq_step(&s->seq, s->now, s->estop);
    for (size_t a = 0U; a < XZ_AXIS_COUNT; ++a) {
        if ((s->busy_left[a] > 0U) && !s->busy_forever[a]) {
            --s->busy_left[a];
            if (s->busy_left[a] == 0U) {
                sim_apply_pending(s, (xz_axis_t)a);
            }
        }
    }
    if (s->plc_ready && (s->seq.state != XZ_STATE_READY)) {
        ++s->violations;
    }
    if (s->vacuum && !vacuum_allowed_in(s->seq.state)) {
        ++s->violations;
    }
    sim_record_state(s);
}

static void sim_run(sim_t *s, uint32_t ms)
{
    for (uint32_t i = 0U; i < ms; ++i) {
        sim_tick(s);
    }
}

static bool sim_run_until_state(sim_t *s, xz_state_t want, uint32_t max_ms)
{
    for (uint32_t i = 0U; (i < max_ms) && (s->seq.state != want); ++i) {
        sim_tick(s);
    }
    return s->seq.state == want;
}

static void sim_submit(sim_t *s, const xz_cmd_t *cmd)
{
    xz_seq_submit(&s->seq, cmd, s->now);
    sim_record_state(s);
}

static xz_cmd_t cmd_pick(uint16_t obj, uint8_t cls, int16_t x_01mm, int16_t corr)
{
    const xz_cmd_t cmd = {.command_type = XZ_CMD_PICK, .obj_id = obj, .class_id = cls,
                          .x_01mm = x_01mm, .y_01mm = 0, .angle_01deg = 0U,
                          .corr_01deg = corr};
    return cmd;
}

static xz_cmd_t cmd_simple(uint8_t type)
{
    const xz_cmd_t cmd = {.command_type = type};
    return cmd;
}

static void sim_boot(sim_t *s)
{
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_BOOT);
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_UNHOMED);
}

/* HOME from UNHOMED/FAULT/READY; verifies FAN0 stays low until READY is reached. */
static void sim_do_home(sim_t *s)
{
    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_HOMING_Z);
    XZ_CHECK(!s->plc_ready);
    bool ready = false;
    for (uint32_t i = 0U; (i < 3000U) && !ready; ++i) {
        sim_tick(s);
        ready = s->seq.state == XZ_STATE_READY;
        if (!ready) {
            XZ_CHECK(!s->plc_ready);
        }
    }
    XZ_CHECK(ready);
}

static const reply_rec_t *reply_at(const sim_t *s, uint32_t i)
{
    static const reply_rec_t none;
    return (i < s->reply_count && i < SIM_MAX_REPLIES) ? &s->replies[i] : &none;
}

static uint32_t count_replies(const sim_t *s, uint8_t type)
{
    uint32_t n = 0U;
    for (uint32_t i = 0U; (i < s->reply_count) && (i < SIM_MAX_REPLIES); ++i) {
        if (reply_type(&s->replies[i]) == type) {
            ++n;
        }
    }
    return n;
}

/* Most recent reply of `type`; an all-zero record (len 0) when there is none. */
static const reply_rec_t *last_reply(const sim_t *s, uint8_t type)
{
    for (uint32_t i = s->reply_count; i > 0U; --i) {
        if ((i <= SIM_MAX_REPLIES) && (reply_type(&s->replies[i - 1U]) == type)) {
            return &s->replies[i - 1U];
        }
    }
    return reply_at(s, SIM_MAX_REPLIES);
}

static void expect_clean_sim(const sim_t *s)
{
    XZ_CHECK_EQ(s->violations, 0U);
    XZ_CHECK_EQ(s->bad_frames, 0U);
}

typedef struct {
    xz_axis_t axis;
    int32_t value;
    xz_state_t state;
} exp_move_t;

static void expect_moves(const sim_t *s, uint32_t from, const exp_move_t *e, size_t n)
{
    XZ_CHECK_EQ(s->move_count - from, n);
    for (size_t i = 0U; (i < n) && ((from + i) < s->move_count) && ((from + i) < SIM_MAX_MOVES);
         ++i) {
        const move_rec_t *m = &s->moves[from + i];
        XZ_CHECK_EQ(m->axis, e[i].axis);
        XZ_CHECK_EQ(m->value, e[i].value);
        XZ_CHECK_EQ(m->state, e[i].state);
    }
}

static void expect_trace(const sim_t *s, const xz_state_t *e, size_t n)
{
    XZ_CHECK_EQ(s->trace_len, n);
    for (size_t i = 0U; (i < n) && (i < s->trace_len); ++i) {
        XZ_CHECK_EQ(s->trace[i], e[i]);
    }
}

/* ---- init / configuration ----------------------------------------------------------- */

static void test_init_requires_every_mandatory_op(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    xz_seq_ops_t bad = s->ops;
    XZ_CHECK_EQ(xz_seq_init(NULL, &s->cfg, &s->ops, &s->plc, NULL, 0U), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_seq_init(&s->seq, NULL, &s->ops, &s->plc, NULL, 0U), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_seq_init(&s->seq, &s->cfg, NULL, &s->plc, NULL, 0U), XZ_ERR_NULL);
    bad.abort_all_axes = NULL;
    XZ_CHECK_EQ(xz_seq_init(&s->seq, &s->cfg, &bad, &s->plc, NULL, 0U), XZ_ERR_NULL);
    bad = s->ops;
    bad.set_vacuum = NULL;
    XZ_CHECK_EQ(xz_seq_init(&s->seq, &s->cfg, &bad, &s->plc, NULL, 0U), XZ_ERR_NULL);
    bad = s->ops;
    bad.set_plc_ready = NULL;
    XZ_CHECK_EQ(xz_seq_init(&s->seq, &s->cfg, &bad, &s->plc, NULL, 0U), XZ_ERR_NULL);
    bad = s->ops;
    bad.emit_reply = NULL;
    XZ_CHECK_EQ(xz_seq_init(&s->seq, &s->cfg, &bad, &s->plc, NULL, 0U), XZ_ERR_NULL);
    /* Unusable sequencer must report fail-safe values. */
    XZ_CHECK_EQ(xz_seq_state(NULL), XZ_STATE_FAULT);
    XZ_CHECK(!xz_seq_is_homed(NULL));
    XZ_CHECK(!xz_seq_plc_ready(NULL));
}

static void test_boot_drives_safe_outputs(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_BOOT);
    XZ_CHECK(s->abort_calls >= 1U);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK(s->vac_false_calls >= 1U);
    XZ_CHECK(s->ready_false_calls >= 1U);
    sim_tick(s);
    XZ_CHECK_EQ(xz_seq_state(&s->seq), XZ_STATE_UNHOMED);
    XZ_CHECK(!xz_seq_is_homed(&s->seq));
    XZ_CHECK(!xz_seq_plc_ready(&s->seq));
    sim_run(s, 100U);
    XZ_CHECK(!s->plc_ready); /* never ready while unhomed */
    XZ_CHECK_EQ(s->ready_rise, 0U);

    const xz_cmd_t st = cmd_simple(XZ_CMD_STATUS);
    sim_submit(s, &st);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_STATUS);
    XZ_CHECK_EQ(r->len, XZ_REPLY_STATUS_LEN);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_NOT_HOMED);
    XZ_CHECK_EQ(r->raw[40], WIRE_BOOT); /* UNHOMED reports "boot" */
    XZ_CHECK_EQ(r->raw[43], 0);
    XZ_CHECK_EQ(r->raw[29], XZ_CMD_STATUS);
    expect_clean_sim(s);
}

static void test_invalid_config_parks_in_fault_and_refuses_everything(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.x_min_01mm = 2000;
    s->cfg.x_max_01mm = 1000; /* inverted */
    sim_start(s);
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_CONFIG_INVALID);
    XZ_CHECK(!s->plc_ready);

    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK_EQ(s->home_z_calls + s->home_x_calls, 0U);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_STATUS);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_REJECTED | XZ_DIAG_CONFIG_INVALID);

    const xz_cmd_t pick = cmd_pick(1U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_REJECTED | XZ_DIAG_CONFIG_INVALID);
    XZ_CHECK_EQ(s->move_count, 0U);
    XZ_CHECK_EQ(s->vac_rise, 0U);
    expect_clean_sim(s);
}

static void test_plc_trigger_required_but_missing_is_config_fault(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s); /* valid wiring first */
    XZ_CHECK_EQ(xz_seq_init(&s->seq, &s->cfg, &s->ops, NULL, NULL, 0U), XZ_OK);
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_CONFIG_INVALID);
}

/* ---- homing ---------------------------------------------------------------------------- */

static void test_home_flow_reaches_ready_with_fan0_high(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_trace_reset(s);

    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);

    /* A second HOME while homing is refused and must not restart motion. */
    sim_run(s, 3U);
    sim_submit(s, &home);
    const reply_rec_t *rej = last_reply(s, XZ_REPLY_STATUS);
    XZ_CHECK_BITS(reply_status(rej), XZ_DIAG_REJECTED);
    XZ_CHECK_EQ(s->home_z_calls, 1U);

    bool ready = false;
    for (uint32_t i = 0U; (i < 3000U) && !ready; ++i) {
        sim_tick(s);
        ready = s->seq.state == XZ_STATE_READY;
        if (!ready) {
            XZ_CHECK(!s->plc_ready);
        }
    }
    XZ_CHECK(ready);
    XZ_CHECK(s->plc_ready);
    XZ_CHECK_EQ(s->ready_rise, 1U);
    XZ_CHECK(xz_seq_is_homed(&s->seq));
    XZ_CHECK(xz_seq_plc_ready(&s->seq));
    XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);

    static const xz_state_t trace[] = {XZ_STATE_UNHOMED, XZ_STATE_HOMING_Z, XZ_STATE_HOMING_X,
                                       XZ_STATE_RETURN_STANDBY, XZ_STATE_READY};
    expect_trace(s, trace, sizeof(trace) / sizeof(trace[0]));
    static const exp_move_t moves[] = {
        {XZ_AXIS_Z, SAFE_Z_STEPS, XZ_STATE_RETURN_STANDBY},
        {XZ_AXIS_X, STANDBY_X_STEPS, XZ_STATE_RETURN_STANDBY},
    };
    expect_moves(s, 0U, moves, sizeof(moves) / sizeof(moves[0]));
    XZ_CHECK_EQ(s->pos[XZ_AXIS_Z], SAFE_Z_STEPS);
    XZ_CHECK_EQ(s->pos[XZ_AXIS_X], STANDBY_X_STEPS);

    /* HOME_RESULT is emitted once, when standby is reached, reporting success. */
    XZ_CHECK_EQ(count_replies(s, XZ_REPLY_HOME_RESULT), 1U);
    const reply_rec_t *hr = last_reply(s, XZ_REPLY_HOME_RESULT);
    XZ_CHECK_EQ(hr->len, XZ_REPLY_HOME_RESULT_LEN);
    XZ_CHECK_BITS(reply_status(hr), XZ_DIAG_SUCCESS);
    XZ_CHECK_NO_BITS(reply_status(hr), XZ_DIAG_NOT_HOMED | XZ_DIAG_REJECTED | XZ_DIAG_HOME_FAILED);
    XZ_CHECK_EQ(hr->raw[40], XZ_AXIS_X);
    XZ_CHECK_EQ(hr->raw[41], XZ_HOME_RESULT_OK);
    XZ_CHECK_EQ(hr->raw[80], XZ_AXIS_Z);
    XZ_CHECK_EQ(hr->raw[81], XZ_HOME_RESULT_OK);

    const xz_cmd_t st = cmd_simple(XZ_CMD_STATUS);
    sim_submit(s, &st);
    const reply_rec_t *sr = last_reply(s, XZ_REPLY_STATUS);
    XZ_CHECK_EQ(sr->raw[40], WIRE_READY);
    XZ_CHECK_EQ(sr->raw[43], XZ_HOMED_ALL);
    XZ_CHECK_NO_BITS(reply_status(sr), XZ_DIAG_NOT_HOMED);
    expect_clean_sim(s);
}

static void test_home_timeout_latches_fault(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.home_timeout_ms = 100U;
    sim_start(s);
    sim_boot(s);
    s->busy_forever[XZ_AXIS_Z] = true;
    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_FAULT, 1000U));
    XZ_CHECK_EQ(s->now - s->home_z_ms, 100U);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_HOME_FAILED);
    XZ_CHECK(!xz_seq_is_homed(&s->seq));
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_EQ(s->ready_rise, 0U);
    XZ_CHECK(s->abort_calls >= 2U); /* boot + fault */
    const reply_rec_t *hr = last_reply(s, XZ_REPLY_HOME_RESULT);
    XZ_CHECK_EQ(count_replies(s, XZ_REPLY_HOME_RESULT), 1U);
    XZ_CHECK_BITS(reply_status(hr), XZ_DIAG_HOME_FAILED);
    XZ_CHECK_EQ(hr->raw[81], XZ_HOME_RESULT_FAILED);
    XZ_CHECK_EQ(s->home_x_calls, 0U);
    expect_clean_sim(s);
}

/* ---- PICK rejection ---------------------------------------------------------------------- */

static void test_pick_rejected_when_unhomed(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    const xz_cmd_t pick = cmd_pick(1U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    XZ_CHECK_EQ(count_replies(s, XZ_REPLY_COMMAND_RESULT), 1U);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_EQ(r->len, XZ_REPLY_COMMAND_RESULT_LEN);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_REJECTED | XZ_DIAG_NOT_HOMED);
    XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_CONFIG_INVALID | XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(rd16(&r->raw[26]), 1U); /* correlates with the request */
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_UNHOMED);
    XZ_CHECK_EQ(s->move_count, 0U);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_EQ(s->seq.rejected_commands, 1U);
    expect_clean_sim(s);
}

static void test_pick_rejected_when_bounds_not_confirmed(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.bounds_confirmed = false;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s); /* homing itself is not gated by calibration sign-off */
    XZ_CHECK(s->plc_ready);

    const uint32_t moves0 = s->move_count;
    const xz_cmd_t pick = cmd_pick(1U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_REJECTED | XZ_DIAG_CONFIG_INVALID);
    XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_NOT_HOMED | XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);
    XZ_CHECK(s->plc_ready); /* a refused command does not disturb the conveyor */
    XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U); /* no fault latched */
    XZ_CHECK_EQ(s->move_count, moves0);
    sim_run(s, 50U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);
    XZ_CHECK_EQ(s->vac_rise, 0U);
    expect_clean_sim(s);
}

static void test_pick_rejected_outside_limits_or_invalid_fields(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.require_plc_trigger = false;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    const uint32_t moves0 = s->move_count;

    const xz_cmd_t too_low = cmd_pick(9U, XZ_CLASS_GOOD, 50, 0);   /* below x_min (100) */
    const xz_cmd_t too_high = cmd_pick(9U, XZ_CLASS_GOOD, 2200, 0); /* above x_max (2139) */
    xz_cmd_t bad_class = cmd_pick(9U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    bad_class.class_id = 3U; /* parser would never deliver this */
    const xz_cmd_t *rejected[] = {&too_low, &too_high, &bad_class};
    for (size_t i = 0U; i < 3U; ++i) {
        sim_submit(s, rejected[i]);
        const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
        XZ_CHECK_BITS(reply_status(r), XZ_DIAG_REJECTED);
        XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_SUCCESS);
        XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);
        XZ_CHECK(s->plc_ready);
    }
    XZ_CHECK_EQ(s->move_count, moves0);
    XZ_CHECK_EQ(s->seq.rejected_commands, 3U);

    /* Rejected picks must not poison the duplicate filter: obj 9 is still usable. */
    const xz_cmd_t ok = cmd_pick(9U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &ok);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_MOVE_X_PICK);
    expect_clean_sim(s);
}


/* ---- live PICK cycles --------------------------------------------------------------------- */

/*
 * Full live PICK gated on a PLC edge. Class 0/1 never rotate; class 2 rotates by
 * r_delta steps (nonzero) and must unwind it in RETURN_STANDBY.
 */
static void run_live_pick(uint8_t cls, int16_t corr, int32_t place_x_steps, int32_t r_delta)
{
    sim_t *s = &g_sim;
    const bool rotate = r_delta != 0;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    XZ_CHECK(s->plc_ready);

    const uint32_t moves0 = s->move_count;
    const uint32_t rise0 = s->ready_rise;
    const uint32_t fall0 = s->ready_fall;
    const uint32_t replies0 = count_replies(s, XZ_REPLY_COMMAND_RESULT);
    const uint16_t obj = (uint16_t)(100U + cls);
    sim_trace_reset(s);

    const xz_cmd_t pick = cmd_pick(obj, cls, PICK_X_01MM, corr);
    sim_submit(s, &pick);
    /* FAN0 must drop LOW the instant the pick is accepted, before any tick. */
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_EQ(s->ready_fall - fall0, 1U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);

    /* Without a PLC edge nothing moves, nothing energizes, FAN0 stays LOW. */
    sim_run(s, 50U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    XZ_CHECK_EQ(s->move_count, moves0);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(!s->plc_ready);

    /* 10 ms PLC pulse (> 8 ms debounce) starts the cycle. */
    s->plc_raw = true;
    bool done = false;
    for (uint32_t i = 0U; (i < 5000U) && !done; ++i) {
        if (i == 10U) {
            s->plc_raw = false;
        }
        sim_tick(s);
        done = s->seq.state == XZ_STATE_READY;
        if (!done) {
            XZ_CHECK(!s->plc_ready); /* LOW until back in READY */
        }
    }
    XZ_CHECK(done);
    XZ_CHECK(s->plc_ready);
    XZ_CHECK_EQ(s->ready_rise - rise0, 1U);
    XZ_CHECK_EQ(s->ready_fall - fall0, 1U);

    /* Vacuum: exactly one energize (in GRIP) and one release (in RELEASE). */
    XZ_CHECK_EQ(s->vac_rise, 1U);
    XZ_CHECK_EQ(s->vac_fall, 1U);
    XZ_CHECK_EQ(s->vac_rise_state, XZ_STATE_VACUUM_GRIP);
    XZ_CHECK_EQ(s->vac_fall_state, XZ_STATE_VACUUM_RELEASE);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(s->vac_fall_ms > s->vac_rise_ms);

    /* Motion order, with the state each command was issued from. */
    exp_move_t em[12];
    size_t n = 0U;
    em[n++] = (exp_move_t){XZ_AXIS_X, PICK_X_STEPS, XZ_STATE_MOVE_X_PICK};
    em[n++] = (exp_move_t){XZ_AXIS_Z, PICK_Z_STEPS, XZ_STATE_MOVE_Z_PICK_DOWN};
    em[n++] = (exp_move_t){XZ_AXIS_Z, SAFE_Z_STEPS, XZ_STATE_MOVE_Z_PICK_UP};
    if (rotate) {
        em[n++] = (exp_move_t){XZ_AXIS_R, r_delta, XZ_STATE_ROTATE_R};
    }
    em[n++] = (exp_move_t){XZ_AXIS_X, place_x_steps, XZ_STATE_MOVE_X_PLACE};
    em[n++] = (exp_move_t){XZ_AXIS_Z, PLACE_Z_STEPS, XZ_STATE_MOVE_Z_PLACE_DOWN};
    em[n++] = (exp_move_t){XZ_AXIS_Z, SAFE_Z_STEPS, XZ_STATE_MOVE_Z_PLACE_UP};
    em[n++] = (exp_move_t){XZ_AXIS_Z, SAFE_Z_STEPS, XZ_STATE_RETURN_STANDBY};
    if (rotate) {
        em[n++] = (exp_move_t){XZ_AXIS_R, -r_delta, XZ_STATE_RETURN_STANDBY};
    }
    em[n++] = (exp_move_t){XZ_AXIS_X, STANDBY_X_STEPS, XZ_STATE_RETURN_STANDBY};
    expect_moves(s, moves0, em, n);
    XZ_CHECK_EQ(s->pos[XZ_AXIS_X], STANDBY_X_STEPS);
    XZ_CHECK_EQ(s->pos[XZ_AXIS_Z], SAFE_Z_STEPS);
    XZ_CHECK_EQ(s->pos[XZ_AXIS_R], 0); /* hose unwound */
    XZ_CHECK_EQ(s->seq.r_offset_steps, 0);

    /* State order; ROTATE_R is a pass-through for classes that do not rotate. */
    xz_state_t want[16];
    size_t w = 0U;
    want[w++] = XZ_STATE_READY;
    want[w++] = XZ_STATE_WAIT_PLC;
    want[w++] = XZ_STATE_MOVE_X_PICK;
    want[w++] = XZ_STATE_MOVE_Z_PICK_DOWN;
    want[w++] = XZ_STATE_VACUUM_GRIP;
    want[w++] = XZ_STATE_MOVE_Z_PICK_UP;
    if (rotate) {
        want[w++] = XZ_STATE_ROTATE_R;
    }
    want[w++] = XZ_STATE_MOVE_X_PLACE;
    want[w++] = XZ_STATE_MOVE_Z_PLACE_DOWN;
    want[w++] = XZ_STATE_VACUUM_RELEASE;
    want[w++] = XZ_STATE_MOVE_Z_PLACE_UP;
    want[w++] = XZ_STATE_RETURN_STANDBY;
    want[w++] = XZ_STATE_READY;
    xz_state_t got[SIM_MAX_TRACE];
    size_t g = 0U;
    for (uint32_t i = 0U; i < s->trace_len; ++i) {
        if (rotate || (s->trace[i] != XZ_STATE_ROTATE_R)) {
            got[g++] = s->trace[i];
        }
    }
    XZ_CHECK_EQ(g, w);
    for (size_t i = 0U; (i < g) && (i < w); ++i) {
        XZ_CHECK_EQ(got[i], want[i]);
    }

    /* Exactly one COMMAND_RESULT for this pick, reporting success. */
    XZ_CHECK_EQ(count_replies(s, XZ_REPLY_COMMAND_RESULT) - replies0, 1U);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_EQ(r->len, XZ_REPLY_COMMAND_RESULT_LEN);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_SUCCESS);
    XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_REJECTED | XZ_DIAG_NOT_HOMED | XZ_DIAG_CANCELLED);
    XZ_CHECK_EQ(rd16(&r->raw[26]), obj);
    XZ_CHECK_EQ(r->raw[28], cls);
    XZ_CHECK_EQ(r->raw[38], 3); /* three BEGUN phases */
    XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
    XZ_CHECK(xz_seq_is_homed(&s->seq));
    expect_clean_sim(s);
}

static void test_live_pick_class1_elco_benar_passes(void)
{
    run_live_pick(XZ_CLASS_GOOD, 900, PASS_X_STEPS, 0);
}

static void test_live_pick_class2_elco_terbalik_rotates_then_passes(void)
{
    run_live_pick(XZ_CLASS_REVERSED, 900, PASS_X_STEPS, 6400);
}

static void test_live_pick_class2_negative_rotation(void)
{
    run_live_pick(XZ_CLASS_REVERSED, -1800, PASS_X_STEPS, -12800);
}

static void test_live_pick_class0_non_elco_rejects_without_rotation(void)
{
    /* corr is nonzero but class 0 (non-elco) must ignore it. */
    run_live_pick(XZ_CLASS_NON_ELCO, 900, REJECT_X_STEPS, 0);
}

static void test_dry_run_never_energizes_vacuum_or_descends(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.dry_run = true;
    s->cfg.require_plc_trigger = false;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);

    const xz_cmd_t pick = cmd_pick(5U, XZ_CLASS_REVERSED, PICK_X_01MM, 900);
    sim_submit(s, &pick);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 5000U));
    XZ_CHECK_EQ(s->vac_rise, 0U);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK_EQ(s->vac_fall, 0U);

    uint32_t z_moves = 0U;
    for (uint32_t i = 0U; (i < s->move_count) && (i < SIM_MAX_MOVES); ++i) {
        if (s->moves[i].axis == XZ_AXIS_Z) {
            ++z_moves;
            XZ_CHECK_EQ(s->moves[i].value, SAFE_Z_STEPS); /* never below safe_z */
        }
    }
    XZ_CHECK(z_moves >= 4U);
    XZ_CHECK_EQ(s->pos[XZ_AXIS_Z], SAFE_Z_STEPS);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_SUCCESS);
    XZ_CHECK(s->plc_ready);
    expect_clean_sim(s);
}

static void test_plc_wait_timeout_cancels_without_fault(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.plc_trigger_timeout_ms = 500U;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    const uint32_t moves0 = s->move_count;
    const uint32_t abort0 = s->abort_calls;

    const xz_cmd_t pick = cmd_pick(3U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    XZ_CHECK(!s->plc_ready);
    sim_run(s, 499U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    XZ_CHECK(!s->plc_ready);
    sim_tick(s); /* 500 ms after acceptance */
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);
    XZ_CHECK(s->plc_ready);

    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_CANCELLED);
    XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_SUCCESS | XZ_DIAG_REJECTED | XZ_DIAG_ABORTED);
    XZ_CHECK_EQ(r->raw[38], 0); /* no phase began */
    XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
    XZ_CHECK(xz_seq_is_homed(&s->seq)); /* still homed: no motion happened */
    XZ_CHECK_EQ(s->move_count, moves0);
    XZ_CHECK_EQ(s->abort_calls, abort0);
    XZ_CHECK_EQ(s->vac_rise, 0U);
    expect_clean_sim(s);
}

static void test_duplicate_and_busy_picks_are_rejected(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.dry_run = true;
    s->cfg.require_plc_trigger = false;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);

    const xz_cmd_t first = cmd_pick(7U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &first);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_MOVE_X_PICK);

    /* Busy: a different object while the first is in flight. */
    const xz_cmd_t other = cmd_pick(8U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &other);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_EQ(reply_status(r), XZ_DIAG_REJECTED);
    XZ_CHECK_EQ(rd16(&r->raw[26]), 8U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_MOVE_X_PICK);

    /* HOME while a pick is running is refused as well. */
    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_STATUS)), XZ_DIAG_REJECTED);
    XZ_CHECK_EQ(s->home_z_calls, 1U); /* only the initial homing */

    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 5000U));
    r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(rd16(&r->raw[26]), 7U);

    /* Duplicate obj_id inside the window. */
    sim_submit(s, &first);
    r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_EQ(reply_status(r), XZ_DIAG_REJECTED);
    XZ_CHECK_EQ(rd16(&r->raw[26]), 7U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);
    XZ_CHECK(s->plc_ready);
    XZ_CHECK_EQ(s->seq.rejected_commands, 3U);

    /* After the window the same obj_id is accepted again. */
    sim_run(s, s->cfg.dedupe_window_ms + 500U);
    sim_submit(s, &first);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_MOVE_X_PICK);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 5000U));
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_SUCCESS);
    expect_clean_sim(s);
}

/* ---- faults ----------------------------------------------------------------------------- */

static void test_estop_mid_vacuum_grip_forces_safe_state_and_needs_healthy_home(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.require_plc_trigger = false;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);

    const xz_cmd_t pick = cmd_pick(21U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_VACUUM_GRIP, 1000U));
    sim_tick(s);
    XZ_CHECK(s->vacuum); /* energized and dwelling */

    const uint32_t abort0 = s->abort_calls;
    const uint32_t vac_false0 = s->vac_false_calls;
    const uint32_t ready_false0 = s->ready_false_calls;
    s->estop = true;
    sim_tick(s);

    /* Same tick: axes aborted, vacuum off, Ready low, ESTOP latched. */
    XZ_CHECK(s->abort_calls > abort0);
    XZ_CHECK(s->vac_false_calls > vac_false0);
    XZ_CHECK(s->ready_false_calls > ready_false0);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_ESTOP);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_ABORTED);
    XZ_CHECK(!xz_seq_is_homed(&s->seq));
    XZ_CHECK_EQ(s->vac_fall, 1U);
    XZ_CHECK_EQ(count_replies(s, XZ_REPLY_COMMAND_RESULT), 1U);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_ABORTED);
    XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(rd16(&r->raw[26]), 21U);

    /* Held E-Stop: nothing recovers, HOME and PICK are refused, outputs stay safe. */
    sim_run(s, 50U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_ESTOP);
    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_STATUS)), XZ_DIAG_REJECTED);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_ESTOP);
    sim_submit(s, &pick);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_REJECTED);
    XZ_CHECK_EQ(s->home_z_calls, 1U);

    /* Releasing the E-Stop is not recovery: fault stays latched, FAN0 low. */
    s->estop = false;
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_ABORTED);
    XZ_CHECK(!s->plc_ready);
    sim_run(s, 20U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);

    /* An active axis fault also blocks recovery. */
    s->fault[XZ_AXIS_X] = true;
    sim_submit(s, &home);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_STATUS)), XZ_DIAG_REJECTED);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK_EQ(s->home_z_calls, 1U);
    sim_run(s, 10U);
    XZ_CHECK(!s->plc_ready);

    /* Healthy hardware: HOME clears the latch and reaches READY again. */
    s->fault[XZ_AXIS_X] = false;
    sim_do_home(s);
    XZ_CHECK_EQ(s->home_z_calls, 2U);
    XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
    XZ_CHECK(xz_seq_is_homed(&s->seq));
    XZ_CHECK(s->plc_ready);
    XZ_CHECK_EQ(s->vac_rise, 1U); /* never re-energized */
    expect_clean_sim(s);
}

static void test_estop_while_idle_drops_ready(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    XZ_CHECK(s->plc_ready);
    s->estop = true;
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_ESTOP);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK(!xz_seq_plc_ready(&s->seq));
    expect_clean_sim(s);
}

static void test_vacuum_max_on_expiry_latches_fault(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.require_plc_trigger = false;
    s->cfg.vacuum_max_on_ms = 300U;
    s->move_ms = 100U; /* slow axes keep the part held past the ceiling */
    XZ_CHECK_EQ(xz_config_validate(&s->cfg), XZ_OK);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);

    const xz_cmd_t pick = cmd_pick(31U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_FAULT, 5000U));
    const uint32_t abort0 = s->abort_calls;
    XZ_CHECK(abort0 >= 3U); /* boot, init, fault... */

    XZ_CHECK_EQ(s->vac_rise, 1U);
    XZ_CHECK_EQ(s->vac_fall, 1U);
    XZ_CHECK_EQ(s->vac_fall_ms - s->vac_rise_ms, 300U); /* hard cutoff, no overshoot */
    XZ_CHECK_EQ(s->vac_rise_state, XZ_STATE_VACUUM_GRIP);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_LIMIT_FAULT);
    XZ_CHECK(xz_vacuum_timed_out(&s->seq.vacuum));
    XZ_CHECK(!xz_seq_is_homed(&s->seq));
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_LIMIT_FAULT);
    XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_SUCCESS);

    /* The fault is sticky: no further motion, vacuum stays off. */
    const uint32_t moves = s->move_count;
    sim_run(s, 500U);
    XZ_CHECK_EQ(s->move_count, moves);
    XZ_CHECK_EQ(s->vac_rise, 1U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);

    /* Healthy HOME clears the vacuum latch too. */
    sim_do_home(s);
    XZ_CHECK(!xz_vacuum_timed_out(&s->seq.vacuum));
    XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
    XZ_CHECK(s->plc_ready);
    expect_clean_sim(s);
}

static void test_move_timeout_latches_fault(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.require_plc_trigger = false;
    s->cfg.move_timeout_ms = 200U;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    const uint32_t moves0 = s->move_count;
    const uint32_t abort0 = s->abort_calls;
    const xz_cmd_t pick = cmd_pick(41U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    sim_tick(s); /* X move issued */
    XZ_CHECK_EQ(s->move_count, moves0 + 1U);
    s->busy_forever[XZ_AXIS_X] = true; /* X never completes */
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_FAULT, 2000U));
    XZ_CHECK_EQ(s->move_count, moves0 + 1U);
    XZ_CHECK_EQ(s->now - s->moves[moves0].time_ms, 200U);
    XZ_CHECK(s->abort_calls > abort0);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_EQ(s->vac_rise, 0U);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_STEP_TIMING_FAULT);
    XZ_CHECK(!xz_seq_is_homed(&s->seq));
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_STEP_TIMING_FAULT);
    XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(count_replies(s, XZ_REPLY_COMMAND_RESULT), 1U);
    expect_clean_sim(s);
}

static void test_axis_driver_fault_mid_pick_latches_fault(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.require_plc_trigger = false;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    const xz_cmd_t pick = cmd_pick(51U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_MOVE_Z_PICK_UP, 1000U));
    XZ_CHECK(s->vacuum);
    const uint32_t abort0 = s->abort_calls;
    s->fault[XZ_AXIS_Z] = true;
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK(s->abort_calls > abort0);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_DRIVER_FAULT);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_DRIVER_FAULT);
    expect_clean_sim(s);
}

static void test_abort_command_mid_pick_aborts_and_latches_until_home(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.require_plc_trigger = false;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    const xz_cmd_t pick = cmd_pick(61U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_MOVE_Z_PICK_UP, 1000U));
    XZ_CHECK(s->vacuum);

    const uint32_t abort0 = s->abort_calls;
    const xz_cmd_t abort_cmd = cmd_simple(XZ_CMD_ABORT);
    sim_submit(s, &abort_cmd);
    XZ_CHECK(s->abort_calls > abort0);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_ABORTED);
    XZ_CHECK(!xz_seq_is_homed(&s->seq));

    /* The aborted pick is answered first, then the ABORT itself with a STATUS. */
    XZ_CHECK(s->reply_count >= 2U);
    const reply_rec_t *pick_reply = reply_at(s, s->reply_count - 2U);
    const reply_rec_t *abort_reply = reply_at(s, s->reply_count - 1U);
    XZ_CHECK_EQ(reply_type(pick_reply), XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(pick_reply), XZ_DIAG_ABORTED);
    XZ_CHECK_NO_BITS(reply_status(pick_reply), XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(reply_type(abort_reply), XZ_REPLY_STATUS);
    XZ_CHECK_EQ(abort_reply->raw[29], XZ_CMD_ABORT);
    XZ_CHECK_BITS(reply_status(abort_reply), XZ_DIAG_ABORTED);

    /* Still latched: ticks do not self-heal, PICK is refused. */
    sim_run(s, 100U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK(!s->plc_ready);
    sim_submit(s, &pick);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_REJECTED);

    sim_do_home(s);
    XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
    XZ_CHECK(s->plc_ready);
    expect_clean_sim(s);
}

static void test_abort_while_ready_drops_ready_and_unhomes(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    XZ_CHECK(s->plc_ready);
    const xz_cmd_t abort_cmd = cmd_simple(XZ_CMD_ABORT);
    sim_submit(s, &abort_cmd);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK(!xz_seq_is_homed(&s->seq));
    expect_clean_sim(s);
}

/* ---- STATUS.state wire encoding ----------------------------------------------------------- */

static uint8_t wire_state(sim_t *s)
{
    const xz_cmd_t st = cmd_simple(XZ_CMD_STATUS);
    sim_submit(s, &st);
    const reply_rec_t *r = last_reply(s, XZ_REPLY_STATUS);
    XZ_CHECK_EQ(r->len, XZ_REPLY_STATUS_LEN);
    return r->raw[40];
}

static void test_status_state_uses_wire_encoding(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_BOOT);
    XZ_CHECK_EQ(wire_state(s), WIRE_BOOT);
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_UNHOMED);
    XZ_CHECK_EQ(wire_state(s), WIRE_BOOT);

    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_HOMING_Z);
    XZ_CHECK_EQ(wire_state(s), WIRE_HOMING);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_HOMING_X, 1000U));
    XZ_CHECK_EQ(wire_state(s), WIRE_HOMING);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_RETURN_STANDBY, 1000U));
    XZ_CHECK_EQ(wire_state(s), WIRE_MOVING);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 1000U));
    XZ_CHECK_EQ(wire_state(s), WIRE_READY);

    /* Every pick state, including WAIT_PLC, is "moving". */
    const xz_cmd_t pick = cmd_pick(1U, XZ_CLASS_REVERSED, PICK_X_01MM, 900);
    sim_submit(s, &pick);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    XZ_CHECK_EQ(wire_state(s), WIRE_MOVING);
    s->plc_raw = true;
    sim_run(s, 10U);
    s->plc_raw = false;
    xz_state_t seen = s->seq.state;
    for (uint32_t i = 0U; (i < 5000U) && (s->seq.state != XZ_STATE_READY); ++i) {
        sim_tick(s);
        if ((s->seq.state != XZ_STATE_READY) && (s->seq.state != seen)) {
            seen = s->seq.state; /* sample once per state: the reply log is bounded */
            XZ_CHECK_EQ(wire_state(s), WIRE_MOVING);
        }
    }
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);
    XZ_CHECK_EQ(wire_state(s), WIRE_READY);

    /* ABORT: FAULT -> 5, and the ABORT's own STATUS reply already reports it. */
    const xz_cmd_t abort_cmd = cmd_simple(XZ_CMD_ABORT);
    sim_submit(s, &abort_cmd);
    XZ_CHECK_EQ(last_reply(s, XZ_REPLY_STATUS)->raw[40], WIRE_FAULT);
    XZ_CHECK_EQ(wire_state(s), WIRE_FAULT);
    expect_clean_sim(s);
}

static void test_status_state_estop_is_aborted_then_fault(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    s->estop = true;
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_ESTOP);
    XZ_CHECK_EQ(wire_state(s), WIRE_ABORTED);
    s->estop = false;
    sim_tick(s);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
    XZ_CHECK_EQ(wire_state(s), WIRE_FAULT);
    expect_clean_sim(s);
}

/* ---- PLC trigger edge ownership ------------------------------------------------------------ */

static void pulse_plc(sim_t *s, uint32_t ms)
{
    s->plc_raw = true;
    sim_run(s, ms);
    s->plc_raw = false;
    sim_run(s, 3U);
}

static void test_edge_latched_before_pick_is_honored(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);
    XZ_CHECK(s->plc_ready);

    /* PLC says "part ready" while READY, before the vision PICK arrives. */
    pulse_plc(s, 12U);
    XZ_CHECK(s->plc.edge_latched);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);

    const xz_cmd_t pick = cmd_pick(10U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    sim_tick(s); /* the latched edge is consumed at once: no second pulse needed */
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_MOVE_X_PICK);
    XZ_CHECK(!s->plc.edge_latched);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 5000U));
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_SUCCESS);
    expect_clean_sim(s);
}

static void test_edge_latched_during_homing_is_discarded_on_ready(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_run(s, 10U); /* PLC input observed stable-inactive: armed */
    const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
    sim_submit(s, &home);
    s->plc_raw = true;
    sim_run(s, 12U);
    s->plc_raw = false;
    XZ_CHECK(s->plc.edge_latched);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 3000U));
    XZ_CHECK(!s->plc.edge_latched);

    const xz_cmd_t pick = cmd_pick(10U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    const uint32_t moves0 = s->move_count;
    sim_submit(s, &pick);
    sim_run(s, 50U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    XZ_CHECK_EQ(s->move_count, moves0);
    expect_clean_sim(s);
}

static void test_rejected_pick_consumes_stale_plc_edge(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);

    pulse_plc(s, 12U);
    XZ_CHECK(s->plc.edge_latched);
    const xz_cmd_t too_far = cmd_pick(10U, XZ_CLASS_GOOD, 2200, 0); /* above x_max */
    sim_submit(s, &too_far);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_REJECTED);
    XZ_CHECK(!s->plc.edge_latched); /* the rejected part's trigger is gone */

    /* The next valid pick must wait for its own trigger. */
    const uint32_t moves0 = s->move_count;
    const xz_cmd_t pick = cmd_pick(11U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    sim_run(s, 50U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    XZ_CHECK_EQ(s->move_count, moves0);
    pulse_plc(s, 12U);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 5000U));
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_SUCCESS);
    expect_clean_sim(s);
}

static void test_rejected_busy_pick_keeps_active_pick_trigger(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);

    const xz_cmd_t first = cmd_pick(10U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &first);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    s->plc_raw = true;
    sim_run(s, 7U); /* still debouncing: edge not yet latched */
    const xz_cmd_t second = cmd_pick(11U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &second); /* rejected (busy) must not disturb the active pick */
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_REJECTED);
    sim_run(s, 6U);
    s->plc_raw = false;
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 5000U));
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(rd16(&last_reply(s, XZ_REPLY_COMMAND_RESULT)->raw[26]), 10U);
    expect_clean_sim(s);
}

static void test_wait_plc_cancel_does_not_poison_retry(void)
{
    sim_t *s = &g_sim;
    sim_reset(s);
    s->cfg.plc_trigger_timeout_ms = 500U;
    sim_start(s);
    sim_boot(s);
    sim_do_home(s);

    const xz_cmd_t pick = cmd_pick(3U, XZ_CLASS_GOOD, PICK_X_01MM, 0);
    sim_submit(s, &pick);
    sim_run(s, 500U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_READY);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_CANCELLED);
    XZ_CHECK_EQ(s->seq.rejected_commands, 0U);

    /* Immediate retry of the same obj_id (inside the dedupe window) is accepted. */
    sim_submit(s, &pick);
    XZ_CHECK_EQ(s->seq.rejected_commands, 0U);
    XZ_CHECK_EQ(s->seq.state, XZ_STATE_WAIT_PLC);
    pulse_plc(s, 12U);
    XZ_CHECK(sim_run_until_state(s, XZ_STATE_READY, 5000U));
    const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
    XZ_CHECK_BITS(reply_status(r), XZ_DIAG_SUCCESS);
    XZ_CHECK_EQ(rd16(&r->raw[26]), 3U);

    /* A completed pick is still deduplicated. */
    sim_submit(s, &pick);
    XZ_CHECK_BITS(reply_status(last_reply(s, XZ_REPLY_COMMAND_RESULT)), XZ_DIAG_REJECTED);
    expect_clean_sim(s);
}

/* ---- E-Stop / ABORT in every long-running state ------------------------------------------ */

static void reach_state(sim_t *s, xz_state_t target)
{
    sim_reset(s);
    s->cfg.require_plc_trigger = (target == XZ_STATE_WAIT_PLC);
    sim_start(s);
    sim_boot(s);
    if ((target == XZ_STATE_HOMING_Z) || (target == XZ_STATE_HOMING_X)) {
        const xz_cmd_t home = cmd_simple(XZ_CMD_HOME);
        sim_submit(s, &home);
    } else {
        sim_do_home(s);
        const uint8_t cls = (target == XZ_STATE_ROTATE_R) ? XZ_CLASS_REVERSED : XZ_CLASS_GOOD;
        const xz_cmd_t pick = cmd_pick(70U, cls, PICK_X_01MM, 900);
        sim_submit(s, &pick);
    }
    XZ_CHECK(sim_run_until_state(s, target, 2000U));
    if (target == XZ_STATE_ROTATE_R) {
        XZ_CHECK(s->vacuum);
    }
}

/* Verifies the immediate safe state after an abort delivered in `target`. */
static void expect_aborted_safe(sim_t *s, xz_state_t target, xz_state_t want_state)
{
    XZ_CHECK_EQ(s->seq.state, want_state);
    XZ_CHECK(!s->vacuum);
    XZ_CHECK(!s->plc_ready);
    XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_ABORTED | XZ_DIAG_POSITION_UNCERTAIN);
    XZ_CHECK(!xz_seq_is_homed(&s->seq));
    XZ_CHECK_EQ(s->seq.homed_mask, 0U);
    XZ_CHECK(!sim_busy(s, XZ_AXIS_X) && !sim_busy(s, XZ_AXIS_Z) && !sim_busy(s, XZ_AXIS_R));

    if ((target == XZ_STATE_HOMING_Z) || (target == XZ_STATE_HOMING_X)) {
        XZ_CHECK_EQ(count_replies(s, XZ_REPLY_HOME_RESULT), 1U);
        const reply_rec_t *hr = last_reply(s, XZ_REPLY_HOME_RESULT);
        XZ_CHECK_BITS(reply_status(hr), XZ_DIAG_ABORTED | XZ_DIAG_HOME_FAILED);
        XZ_CHECK_NO_BITS(reply_status(hr), XZ_DIAG_SUCCESS);
        XZ_CHECK_EQ(hr->raw[41], XZ_HOME_RESULT_ABORTED); /* X never finished */
        XZ_CHECK_EQ(hr->raw[81],
                    (target == XZ_STATE_HOMING_X) ? XZ_HOME_RESULT_OK : XZ_HOME_RESULT_ABORTED);
    } else {
        XZ_CHECK_EQ(count_replies(s, XZ_REPLY_COMMAND_RESULT), 1U);
        const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
        XZ_CHECK_BITS(reply_status(r), XZ_DIAG_ABORTED);
        XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_SUCCESS | XZ_DIAG_CANCELLED);
        XZ_CHECK_EQ(rd16(&r->raw[26]), 70U);
    }
    const uint32_t moves = s->move_count;
    sim_run(s, 100U);
    XZ_CHECK_EQ(s->move_count, moves); /* nothing resumes */
    XZ_CHECK(!s->plc_ready);
}

static const xz_state_t k_abort_states[] = {XZ_STATE_HOMING_Z, XZ_STATE_HOMING_X,
                                            XZ_STATE_WAIT_PLC, XZ_STATE_ROTATE_R,
                                            XZ_STATE_RETURN_STANDBY};

static void test_estop_in_long_running_states(void)
{
    sim_t *s = &g_sim;
    for (size_t i = 0U; i < (sizeof(k_abort_states) / sizeof(k_abort_states[0])); ++i) {
        const xz_state_t target = k_abort_states[i];
        reach_state(s, target);
        const uint32_t abort0 = s->abort_calls;
        s->estop = true;
        sim_tick(s);
        XZ_CHECK(s->abort_calls > abort0);
        expect_aborted_safe(s, target, XZ_STATE_ESTOP);
        XZ_CHECK_EQ(wire_state(s), WIRE_ABORTED);

        /* Releasing E-Stop leaves FAULT; only a healthy HOME recovers. */
        s->estop = false;
        sim_tick(s);
        XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
        sim_do_home(s);
        XZ_CHECK(s->plc_ready);
        XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
        expect_clean_sim(s);
    }
}

static void test_abort_command_in_long_running_states(void)
{
    sim_t *s = &g_sim;
    for (size_t i = 0U; i < (sizeof(k_abort_states) / sizeof(k_abort_states[0])); ++i) {
        const xz_state_t target = k_abort_states[i];
        reach_state(s, target);
        const uint32_t abort0 = s->abort_calls;
        const xz_cmd_t abort_cmd = cmd_simple(XZ_CMD_ABORT);
        sim_submit(s, &abort_cmd);
        XZ_CHECK(s->abort_calls > abort0);
        expect_aborted_safe(s, target, XZ_STATE_FAULT);
        XZ_CHECK_EQ(wire_state(s), WIRE_FAULT);
        sim_do_home(s);
        XZ_CHECK(s->plc_ready);
        XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
        expect_clean_sim(s);
    }
}

/* ---- move issue failure ------------------------------------------------------------------ */

typedef struct {
    xz_axis_t axis;
    xz_state_t state;
    uint8_t cls;
    uint8_t begun_phases;
    bool vacuum_was_on;
} move_fail_case_t;

static void test_move_issue_failure_latches_driver_fault(void)
{
    static const move_fail_case_t cases[] = {
        {XZ_AXIS_X, XZ_STATE_MOVE_X_PICK, XZ_CLASS_GOOD, 0U, false},
        {XZ_AXIS_Z, XZ_STATE_MOVE_Z_PICK_DOWN, XZ_CLASS_GOOD, 1U, false},
        {XZ_AXIS_R, XZ_STATE_ROTATE_R, XZ_CLASS_REVERSED, 3U, true},
    };
    sim_t *s = &g_sim;
    for (size_t i = 0U; i < (sizeof(cases) / sizeof(cases[0])); ++i) {
        const move_fail_case_t *c = &cases[i];
        sim_reset(s);
        s->cfg.require_plc_trigger = false;
        sim_start(s);
        sim_boot(s);
        sim_do_home(s);
        const uint32_t abort0 = s->abort_calls;
        const uint32_t moves0 = s->move_count;

        s->move_err[(size_t)c->axis] = XZ_ERR_HW;
        const xz_cmd_t pick = cmd_pick(80U, c->cls, PICK_X_01MM, 900);
        sim_submit(s, &pick);
        XZ_CHECK(sim_run_until_state(s, XZ_STATE_FAULT, 2000U));

        /* The refused move is the last attempt, issued from the expected state. */
        XZ_CHECK(s->move_count > moves0);
        XZ_CHECK_EQ(s->moves[s->move_count - 1U].axis, c->axis);
        XZ_CHECK_EQ(s->moves[s->move_count - 1U].state, c->state);
        XZ_CHECK(s->abort_calls > abort0);
        XZ_CHECK(!s->vacuum);
        XZ_CHECK(!s->plc_ready);
        XZ_CHECK_EQ(s->vac_rise, c->vacuum_was_on ? 1U : 0U);
        XZ_CHECK_EQ(s->vac_fall, c->vacuum_was_on ? 1U : 0U);
        XZ_CHECK_BITS(xz_seq_faults(&s->seq), XZ_DIAG_DRIVER_FAULT | XZ_DIAG_POSITION_UNCERTAIN);
        XZ_CHECK(!xz_seq_is_homed(&s->seq));

        XZ_CHECK_EQ(count_replies(s, XZ_REPLY_COMMAND_RESULT), 1U);
        const reply_rec_t *r = last_reply(s, XZ_REPLY_COMMAND_RESULT);
        XZ_CHECK_BITS(reply_status(r), XZ_DIAG_DRIVER_FAULT);
        XZ_CHECK_NO_BITS(reply_status(r), XZ_DIAG_SUCCESS | XZ_DIAG_REJECTED);
        XZ_CHECK_EQ(r->raw[38], c->begun_phases);
        XZ_CHECK_EQ(wire_state(s), WIRE_FAULT);

        /* Sticky until the driver is healthy and HOME is requested. */
        const uint32_t moves = s->move_count;
        sim_run(s, 100U);
        XZ_CHECK_EQ(s->move_count, moves);
        XZ_CHECK_EQ(s->seq.state, XZ_STATE_FAULT);
        s->move_err[(size_t)c->axis] = XZ_OK;
        sim_do_home(s);
        XZ_CHECK_EQ(xz_seq_faults(&s->seq), 0U);
        XZ_CHECK(s->plc_ready);
        expect_clean_sim(s);
    }
}

int main(void)
{
    XZ_RUN(test_init_requires_every_mandatory_op);
    XZ_RUN(test_boot_drives_safe_outputs);
    XZ_RUN(test_invalid_config_parks_in_fault_and_refuses_everything);
    XZ_RUN(test_plc_trigger_required_but_missing_is_config_fault);
    XZ_RUN(test_home_flow_reaches_ready_with_fan0_high);
    XZ_RUN(test_home_timeout_latches_fault);
    XZ_RUN(test_pick_rejected_when_unhomed);
    XZ_RUN(test_pick_rejected_when_bounds_not_confirmed);
    XZ_RUN(test_pick_rejected_outside_limits_or_invalid_fields);
    XZ_RUN(test_live_pick_class1_elco_benar_passes);
    XZ_RUN(test_live_pick_class2_elco_terbalik_rotates_then_passes);
    XZ_RUN(test_live_pick_class2_negative_rotation);
    XZ_RUN(test_live_pick_class0_non_elco_rejects_without_rotation);
    XZ_RUN(test_dry_run_never_energizes_vacuum_or_descends);
    XZ_RUN(test_plc_wait_timeout_cancels_without_fault);
    XZ_RUN(test_duplicate_and_busy_picks_are_rejected);
    XZ_RUN(test_estop_mid_vacuum_grip_forces_safe_state_and_needs_healthy_home);
    XZ_RUN(test_estop_while_idle_drops_ready);
    XZ_RUN(test_vacuum_max_on_expiry_latches_fault);
    XZ_RUN(test_move_timeout_latches_fault);
    XZ_RUN(test_axis_driver_fault_mid_pick_latches_fault);
    XZ_RUN(test_abort_command_mid_pick_aborts_and_latches_until_home);
    XZ_RUN(test_abort_while_ready_drops_ready_and_unhomes);
    XZ_RUN(test_status_state_uses_wire_encoding);
    XZ_RUN(test_status_state_estop_is_aborted_then_fault);
    XZ_RUN(test_edge_latched_before_pick_is_honored);
    XZ_RUN(test_edge_latched_during_homing_is_discarded_on_ready);
    XZ_RUN(test_rejected_pick_consumes_stale_plc_edge);
    XZ_RUN(test_rejected_busy_pick_keeps_active_pick_trigger);
    XZ_RUN(test_wait_plc_cancel_does_not_poison_retry);
    XZ_RUN(test_estop_in_long_running_states);
    XZ_RUN(test_abort_command_in_long_running_states);
    XZ_RUN(test_move_issue_failure_latches_driver_fault);
    return xz_test_finish("xz_sequencer");
}
