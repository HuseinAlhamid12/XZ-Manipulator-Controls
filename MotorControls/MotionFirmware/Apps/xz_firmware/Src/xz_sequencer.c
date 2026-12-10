#include "xz_sequencer.h"

#include "xz_kinematics.h"

#define SEQ_NO_PHASE        0xFFU
#define SEQ_PHASE_X_PICK    0U
#define SEQ_PHASE_Z_DOWN    1U
#define SEQ_PHASE_Z_UP      2U
/* Corrupted FSM state: treat like an abort of unknown motion. */
#define SEQ_FAULT_INTERNAL  (XZ_DIAG_ABORTED | XZ_DIAG_POSITION_UNCERTAIN)

static uint32_t elapsed_ms(uint32_t now_ms, uint32_t since_ms)
{
    return (uint32_t)(now_ms - since_ms);
}

/* STATUS.state wire codes (docs/architecture/motion_diagnostics_design.md). */
#define SEQ_WIRE_BOOT       0U
#define SEQ_WIRE_HOMING     1U
#define SEQ_WIRE_READY      2U
#define SEQ_WIRE_MOVING     3U
#define SEQ_WIRE_ABORTED    4U
#define SEQ_WIRE_FAULT      5U

/* Exhaustive internal-state -> wire-state mapping. */
static uint8_t xz_state_to_wire(xz_state_t state)
{
    switch (state) {
    case XZ_STATE_BOOT:
    case XZ_STATE_UNHOMED:
        return SEQ_WIRE_BOOT;
    case XZ_STATE_HOMING_Z:
    case XZ_STATE_HOMING_X:
        return SEQ_WIRE_HOMING;
    case XZ_STATE_READY:
        return SEQ_WIRE_READY;
    case XZ_STATE_WAIT_PLC:
    case XZ_STATE_MOVE_X_PICK:
    case XZ_STATE_MOVE_Z_PICK_DOWN:
    case XZ_STATE_VACUUM_GRIP:
    case XZ_STATE_MOVE_Z_PICK_UP:
    case XZ_STATE_ROTATE_R:
    case XZ_STATE_MOVE_X_PLACE:
    case XZ_STATE_MOVE_Z_PLACE_DOWN:
    case XZ_STATE_VACUUM_RELEASE:
    case XZ_STATE_MOVE_Z_PLACE_UP:
    case XZ_STATE_RETURN_STANDBY:
        return SEQ_WIRE_MOVING;
    case XZ_STATE_ESTOP:
        return SEQ_WIRE_ABORTED;
    case XZ_STATE_FAULT:
    default: /* corrupted enum value: report fault */
        return SEQ_WIRE_FAULT;
    }
}

/* ---- Outputs ---------------------------------------------------------------- */

static bool seq_plc_ready_level(const xz_seq_t *s)
{
    const xz_plc_ready_inputs_t in = {
        .homed = s->homed && (s->homed_mask == XZ_HOMED_ALL),
        .state_ready = s->state == XZ_STATE_READY,
        .faulted = (s->faults != 0U) || !s->config_ok,
        .estop_active = s->estop_input || (s->state == XZ_STATE_ESTOP),
        .pick_in_progress = s->pick_active || s->home_active,
    };
    return xz_plc_ready_compute(&in);
}

static void apply_outputs(const xz_seq_t *s)
{
    s->ops->set_vacuum(s->ops->ctx, xz_vacuum_output(&s->vacuum));
    s->ops->set_plc_ready(s->ops->ctx, seq_plc_ready_level(s));
}

static void enter_state(xz_seq_t *s, xz_state_t next)
{
    s->state = next;
    s->state_entry_ms = s->now_ms;
    s->move_start_ms = s->now_ms;
    s->substep = 0U;
    if ((next == XZ_STATE_READY) && (s->plc != NULL)) {
        /* Only triggers arriving while READY (or later) may start a pick. */
        const bool stale_edge = xz_plc_in_consume_edge(s->plc);
        (void)stale_edge;
    }
    apply_outputs(s);
}

/* ---- Replies ---------------------------------------------------------------- */

static uint32_t base_status_bits(const xz_seq_t *s)
{
    const bool homed = s->homed && (s->homed_mask == XZ_HOMED_ALL);
    return s->faults | (homed ? 0U : XZ_DIAG_NOT_HOMED);
}

static xz_reply_header_t make_header(const xz_seq_t *s, const xz_cmd_t *cmd,
                                     uint32_t command_seq, uint32_t status_bits)
{
    xz_reply_header_t hdr = {
        .record_seq = s->record_seq + 1U,
        .timestamp_ms = s->now_ms,
        .command_seq = command_seq,
        .home_epoch = s->home_epoch,
        .status_bits = status_bits,
        .config_id = s->cfg->config_id,
    };
    if (cmd != NULL) {
        hdr.command = *cmd;
    }
    return hdr;
}

static void transmit(xz_seq_t *s, xz_err_t encode_err, size_t len)
{
    if ((encode_err == XZ_OK) && s->ops->emit_reply(s->ops->ctx, s->tx_buf, len)) {
        ++s->record_seq;
    } else {
        ++s->tx_record_drops;
    }
}

static void emit_status(xz_seq_t *s, const xz_cmd_t *cmd, uint32_t command_seq,
                        uint32_t extra_bits)
{
    xz_diag_status_t st = {0};
    st.x_health_age_ms = UINT16_MAX;
    st.z_health_age_ms = UINT16_MAX;
    if (s->ops->fill_status_hw != NULL) {
        s->ops->fill_status_hw(s->ops->ctx, &st);
    }
    /* Sequencer-owned fields are written last so the hook cannot alter them. */
    st.state = xz_state_to_wire(s->state);
    st.command_queue_depth = (s->pick_active || s->home_active) ? 1U : 0U;
    st.homed_mask = s->homed_mask;
    if (s->parser != NULL) {
        st.rx_crc_errors = s->parser->crc_errors;
        st.rx_format_errors = s->parser->format_errors;
    }
    st.rejected_commands = s->rejected_commands;
    st.tx_record_drops = s->tx_record_drops;
    const xz_reply_header_t hdr =
        make_header(s, cmd, command_seq, base_status_bits(s) | extra_bits);
    size_t len = 0U;
    const xz_err_t err = xz_proto_encode_status(&hdr, &st, s->tx_buf, sizeof(s->tx_buf), &len);
    transmit(s, err, len);
}

static void emit_home_result(xz_seq_t *s, uint32_t status_bits)
{
    xz_diag_home_t home[XZ_REPLY_HOME_AXES] = {{0}};
    for (uint8_t i = 0U; i < XZ_REPLY_HOME_AXES; ++i) {
        home[i].axis = i; /* index 0 = X, 1 = Z (matches xz_axis_t) */
        home[i].result = s->home_result[i];
    }
    const xz_reply_header_t hdr = make_header(s, &s->home_cmd, s->home_seq, status_bits);
    size_t len = 0U;
    const xz_err_t err =
        xz_proto_encode_home_result(&hdr, home, s->tx_buf, sizeof(s->tx_buf), &len);
    transmit(s, err, len);
}

/* plan/flags may be NULL for picks refused before planning. */
static void emit_command_result(xz_seq_t *s, const xz_cmd_t *cmd, uint32_t command_seq,
                                uint32_t status_bits, const xz_pick_plan_t *plan,
                                const uint16_t *flags)
{
    xz_diag_phase_t ph[XZ_REPLY_PHASES] = {{0}};
    const int32_t requested[XZ_REPLY_PHASES] = {
        (cmd != NULL) ? (int32_t)cmd->x_01mm : 0, s->cfg->pick_depth_01mm, s->cfg->safe_z_01mm
    };
    uint8_t phase_count = 0U;
    for (uint8_t i = 0U; i < XZ_REPLY_PHASES; ++i) {
        ph[i].axis = (uint8_t)((i == SEQ_PHASE_X_PICK) ? XZ_AXIS_X : XZ_AXIS_Z);
        ph[i].phase = (uint8_t)(i + 1U);
        ph[i].requested_target_01mm = requested[i];
        ph[i].step_angle_udeg = XZ_STEP_ANGLE_UDEG;
        if (flags != NULL) {
            ph[i].axis_flags = flags[i];
            if ((flags[i] & XZ_PH_BEGUN) != 0U) {
                ++phase_count;
            }
        }
    }
    if (plan != NULL) {
        ph[SEQ_PHASE_X_PICK].applied_target_01mm = plan->pick_x_01mm;
        ph[SEQ_PHASE_X_PICK].target_position_steps = plan->pick_x_steps;
        ph[SEQ_PHASE_Z_DOWN].applied_target_01mm = plan->pick_z_01mm;
        ph[SEQ_PHASE_Z_DOWN].target_position_steps = plan->pick_z_steps;
        ph[SEQ_PHASE_Z_UP].applied_target_01mm = s->cfg->safe_z_01mm;
        ph[SEQ_PHASE_Z_UP].target_position_steps = s->safe_z_steps;
    }
    const xz_reply_header_t hdr = make_header(s, cmd, command_seq, status_bits);
    size_t len = 0U;
    const xz_err_t err = xz_proto_encode_command_result(&hdr, phase_count, ph, s->tx_buf,
                                                        sizeof(s->tx_buf), &len);
    transmit(s, err, len);
}

/* ---- Faults ----------------------------------------------------------------- */

/* Terminate any accepted command with the (already latched) fault bits. */
static void finish_active_on_fault(xz_seq_t *s, uint32_t cause_bits)
{
    if (s->pick_active) {
        s->pick_active = false;
        emit_command_result(s, &s->pick_cmd, s->pick_seq, base_status_bits(s), &s->plan,
                            s->phase_flags);
    }
    if (s->home_active) {
        s->home_active = false;
        const uint8_t code = ((cause_bits & XZ_DIAG_ABORTED) != 0U) ? XZ_HOME_RESULT_ABORTED
                                                                     : XZ_HOME_RESULT_FAILED;
        for (uint8_t i = 0U; i < XZ_REPLY_HOME_AXES; ++i) {
            if (s->home_result[i] != XZ_HOME_RESULT_OK) {
                s->home_result[i] = code;
            }
        }
        emit_home_result(s, base_status_bits(s) | XZ_DIAG_HOME_FAILED);
    }
}

/*
 * Stop everything, de-energize, drop Ready, invalidate homing and latch
 * cause_bits. Remains in ESTOP while E-Stop is active.
 */
static void latch_fault(xz_seq_t *s, uint32_t cause_bits, xz_state_t target)
{
    s->ops->abort_all_axes(s->ops->ctx);
    xz_vacuum_force_off(&s->vacuum);
    s->ops->set_vacuum(s->ops->ctx, false);
    s->ops->set_plc_ready(s->ops->ctx, false);
    s->faults |= cause_bits | XZ_DIAG_POSITION_UNCERTAIN;
    s->homed = false;
    s->homed_mask = 0U;
    finish_active_on_fault(s, cause_bits);
    enter_state(s, (s->state == XZ_STATE_ESTOP) ? XZ_STATE_ESTOP : target);
}

static bool any_axis_fault(const xz_seq_t *s)
{
    return s->ops->axis_fault(s->ops->ctx, XZ_AXIS_X)
        || s->ops->axis_fault(s->ops->ctx, XZ_AXIS_Z)
        || s->ops->axis_fault(s->ops->ctx, XZ_AXIS_R);
}

/* ---- Motion helpers --------------------------------------------------------- */

static xz_err_t issue_move(const xz_seq_t *s, xz_axis_t axis, int32_t steps)
{
    switch (axis) {
    case XZ_AXIS_X:
        return s->ops->move_x(s->ops->ctx, steps);
    case XZ_AXIS_Z:
        return s->ops->move_z(s->ops->ctx, steps);
    case XZ_AXIS_R:
        return s->ops->move_r(s->ops->ctx, steps);
    default:
        return XZ_ERR_RANGE;
    }
}

static void mark_phase(xz_seq_t *s, uint8_t phase, uint16_t flag)
{
    if (phase < XZ_REPLY_PHASES) {
        s->phase_flags[phase] = (uint16_t)(s->phase_flags[phase] | flag);
    }
}

/*
 * Two-substep move starting at substep `base`: issue, then wait for
 * completion. Returns true once complete (substep advanced to base + 2).
 * Latches a fault (and returns false) on issue failure or timeout.
 */
static bool step_move(xz_seq_t *s, xz_axis_t axis, int32_t steps, uint8_t phase, uint8_t base)
{
    if (s->substep == base) {
        if (issue_move(s, axis, steps) != XZ_OK) {
            latch_fault(s, XZ_DIAG_DRIVER_FAULT, XZ_STATE_FAULT);
            return false;
        }
        s->move_start_ms = s->now_ms;
        s->substep = (uint8_t)(base + 1U);
        mark_phase(s, phase, (uint16_t)(XZ_PH_BEGUN | (s->homed ? XZ_PH_HOME : 0U)));
        return false;
    }
    if (s->substep != (uint8_t)(base + 1U)) {
        return s->substep > base; /* already completed earlier in this state */
    }
    if (s->ops->axis_busy(s->ops->ctx, axis)) {
        if (elapsed_ms(s->now_ms, s->move_start_ms) >= s->cfg->move_timeout_ms) {
            latch_fault(s, XZ_DIAG_STEP_TIMING_FAULT, XZ_STATE_FAULT);
        }
        return false;
    }
    mark_phase(s, phase, (uint16_t)XZ_PH_COMPLETE);
    s->substep = (uint8_t)(base + 2U);
    return true;
}

/* Homing: issue on substep 0, then wait for the axis to go idle. */
static bool step_home(xz_seq_t *s, xz_axis_t axis)
{
    if (s->substep == 0U) {
        const xz_err_t err = (axis == XZ_AXIS_Z) ? s->ops->start_home_z(s->ops->ctx)
                                                 : s->ops->start_home_x(s->ops->ctx);
        if (err != XZ_OK) {
            latch_fault(s, XZ_DIAG_HOME_FAILED, XZ_STATE_FAULT);
            return false;
        }
        s->move_start_ms = s->now_ms;
        s->substep = 1U;
        return false;
    }
    if (s->ops->axis_busy(s->ops->ctx, axis)) {
        if (elapsed_ms(s->now_ms, s->move_start_ms) >= s->cfg->home_timeout_ms) {
            latch_fault(s, XZ_DIAG_HOME_FAILED, XZ_STATE_FAULT);
        }
        return false;
    }
    s->home_result[(uint8_t)axis] = XZ_HOME_RESULT_OK;
    s->homed_mask = (uint8_t)(s->homed_mask | ((axis == XZ_AXIS_Z) ? XZ_HOMED_Z : XZ_HOMED_X));
    return true;
}

static bool dwell_done(xz_seq_t *s, uint32_t dwell_ms)
{
    return elapsed_ms(s->now_ms, s->move_start_ms) >= dwell_ms;
}

/* ---- State handlers --------------------------------------------------------- */

static void finish_cycle(xz_seq_t *s)
{
    if (s->home_active) {
        s->home_active = false;
        emit_home_result(s, base_status_bits(s) | XZ_DIAG_SUCCESS);
    }
    if (s->pick_active) {
        s->pick_active = false;
        emit_command_result(s, &s->pick_cmd, s->pick_seq, base_status_bits(s) | XZ_DIAG_SUCCESS,
                            &s->plan, s->phase_flags);
    }
    enter_state(s, XZ_STATE_READY);
}

/* Z to safe height, unwind R (vacuum hose), then X to standby; strictly sequential. */
static void state_return_standby(xz_seq_t *s)
{
    if ((s->substep < 2U) && !step_move(s, XZ_AXIS_Z, s->safe_z_steps, SEQ_NO_PHASE, 0U)) {
        return;
    }
    if (s->substep < 4U) {
        if (s->r_offset_steps == 0) {
            s->substep = 4U;
        } else if (step_move(s, XZ_AXIS_R, -s->r_offset_steps, SEQ_NO_PHASE, 2U)) {
            s->r_offset_steps = 0;
        } else {
            return;
        }
    }
    if ((s->substep < 6U) && !step_move(s, XZ_AXIS_X, s->standby_x_steps, SEQ_NO_PHASE, 4U)) {
        return;
    }
    finish_cycle(s);
}

static void state_vacuum(xz_seq_t *s, bool energize, uint32_t dwell_ms, xz_state_t next)
{
    if (s->substep == 0U) {
        const bool on = energize && !s->cfg->dry_run;
        if (xz_vacuum_request(&s->vacuum, on, s->now_ms) != XZ_OK) {
            latch_fault(s, XZ_DIAG_LIMIT_FAULT, XZ_STATE_FAULT);
            return;
        }
        s->ops->set_vacuum(s->ops->ctx, xz_vacuum_output(&s->vacuum));
        s->move_start_ms = s->now_ms;
        s->substep = 1U;
        return;
    }
    if (dwell_done(s, dwell_ms)) {
        enter_state(s, next);
    }
}

static void state_wait_plc(xz_seq_t *s)
{
    if ((s->plc != NULL) && xz_plc_in_consume_edge(s->plc)) {
        enter_state(s, XZ_STATE_MOVE_X_PICK);
        return;
    }
    if (elapsed_ms(s->now_ms, s->state_entry_ms) >= s->cfg->plc_trigger_timeout_ms) {
        /* No motion happened: cancel the pick without latching a fault. */
        s->pick_active = false;
        /* A cancelled pick never moved: let the vision system retry this obj_id. */
        xz_dedupe_forget(&s->dedupe, s->pick_cmd.obj_id);
        emit_command_result(s, &s->pick_cmd, s->pick_seq,
                            base_status_bits(s) | XZ_DIAG_CANCELLED, &s->plan, s->phase_flags);
        enter_state(s, XZ_STATE_READY);
    }
}

static void run_state(xz_seq_t *s)
{
    switch (s->state) {
    case XZ_STATE_BOOT:
        s->ops->abort_all_axes(s->ops->ctx);
        xz_vacuum_force_off(&s->vacuum);
        enter_state(s, s->config_ok ? XZ_STATE_UNHOMED : XZ_STATE_FAULT);
        break;
    case XZ_STATE_UNHOMED:
    case XZ_STATE_READY:
        break;
    case XZ_STATE_HOMING_Z:
        if (step_home(s, XZ_AXIS_Z)) {
            enter_state(s, XZ_STATE_HOMING_X);
        }
        break;
    case XZ_STATE_HOMING_X:
        if (step_home(s, XZ_AXIS_X)) {
            s->homed = true;
            s->r_offset_steps = 0;
            ++s->home_epoch;
            enter_state(s, XZ_STATE_RETURN_STANDBY);
        }
        break;
    case XZ_STATE_WAIT_PLC:
        state_wait_plc(s);
        break;
    case XZ_STATE_MOVE_X_PICK:
        if (step_move(s, XZ_AXIS_X, s->plan.pick_x_steps, SEQ_PHASE_X_PICK, 0U)) {
            enter_state(s, XZ_STATE_MOVE_Z_PICK_DOWN);
        }
        break;
    case XZ_STATE_MOVE_Z_PICK_DOWN:
        if (step_move(s, XZ_AXIS_Z, s->plan.pick_z_steps, SEQ_PHASE_Z_DOWN, 0U)) {
            enter_state(s, XZ_STATE_VACUUM_GRIP);
        }
        break;
    case XZ_STATE_VACUUM_GRIP:
        state_vacuum(s, true, s->cfg->vacuum_grip_dwell_ms, XZ_STATE_MOVE_Z_PICK_UP);
        break;
    case XZ_STATE_MOVE_Z_PICK_UP:
        if (step_move(s, XZ_AXIS_Z, s->safe_z_steps, SEQ_PHASE_Z_UP, 0U)) {
            enter_state(s, XZ_STATE_ROTATE_R);
        }
        break;
    case XZ_STATE_ROTATE_R:
        if (s->plan.r_delta_steps == 0) {
            enter_state(s, XZ_STATE_MOVE_X_PLACE);
        } else if (step_move(s, XZ_AXIS_R, s->plan.r_delta_steps, SEQ_NO_PHASE, 0U)) {
            s->r_offset_steps += s->plan.r_delta_steps;
            enter_state(s, XZ_STATE_MOVE_X_PLACE);
        } else {
            /* rotation in progress */
        }
        break;
    case XZ_STATE_MOVE_X_PLACE:
        if (step_move(s, XZ_AXIS_X, s->plan.place_x_steps, SEQ_NO_PHASE, 0U)) {
            enter_state(s, XZ_STATE_MOVE_Z_PLACE_DOWN);
        }
        break;
    case XZ_STATE_MOVE_Z_PLACE_DOWN:
        if (step_move(s, XZ_AXIS_Z, s->plan.place_z_steps, SEQ_NO_PHASE, 0U)) {
            enter_state(s, XZ_STATE_VACUUM_RELEASE);
        }
        break;
    case XZ_STATE_VACUUM_RELEASE:
        state_vacuum(s, false, s->cfg->vacuum_release_dwell_ms, XZ_STATE_MOVE_Z_PLACE_UP);
        break;
    case XZ_STATE_MOVE_Z_PLACE_UP:
        if (step_move(s, XZ_AXIS_Z, s->safe_z_steps, SEQ_NO_PHASE, 0U)) {
            enter_state(s, XZ_STATE_RETURN_STANDBY);
        }
        break;
    case XZ_STATE_RETURN_STANDBY:
        state_return_standby(s);
        break;
    case XZ_STATE_FAULT:
        xz_vacuum_force_off(&s->vacuum);
        break;
    case XZ_STATE_ESTOP:
        xz_vacuum_force_off(&s->vacuum);
        if (!s->estop_input) {
            /* Released: faults stay latched until an accepted HOME. */
            enter_state(s, XZ_STATE_FAULT);
        }
        break;
    default:
        latch_fault(s, SEQ_FAULT_INTERNAL, XZ_STATE_FAULT);
        break;
    }
}

/* ---- Command handling ------------------------------------------------------- */

/* Build the motion plan; returns DIAG bits explaining a refusal (0 = plannable). */
static uint32_t plan_pick(const xz_seq_t *s, const xz_cmd_t *cmd, xz_pick_plan_t *plan)
{
    const xz_config_t *cfg = s->cfg;
    int32_t bin_x = 0;
    bool needs_rotate = false;
    if (xz_kin_select_bin(cmd->class_id, cfg, &bin_x, &needs_rotate) != XZ_OK) {
        return XZ_DIAG_CONFIG_INVALID;
    }
    plan->pick_x_01mm = cmd->x_01mm;
    plan->pick_z_01mm = cfg->dry_run ? cfg->safe_z_01mm : cfg->pick_depth_01mm;
    plan->place_x_01mm = bin_x;
    plan->place_z_01mm = cfg->dry_run ? cfg->safe_z_01mm : cfg->place_z_01mm;
    if (!xz_kin_x_within_limits(cfg, plan->pick_x_01mm)
        || !xz_kin_x_within_limits(cfg, plan->place_x_01mm)
        || !xz_kin_z_within_limits(cfg, plan->pick_z_01mm)
        || !xz_kin_z_within_limits(cfg, plan->place_z_01mm)) {
        return XZ_DIAG_LIMIT_FAULT;
    }
    plan->r_delta_steps = 0;
    const bool converted =
        (xz_kin_x_01mm_to_steps(plan->pick_x_01mm, &plan->pick_x_steps) == XZ_OK)
        && (xz_kin_z_01mm_to_steps(plan->pick_z_01mm, &plan->pick_z_steps) == XZ_OK)
        && (xz_kin_x_01mm_to_steps(plan->place_x_01mm, &plan->place_x_steps) == XZ_OK)
        && (xz_kin_z_01mm_to_steps(plan->place_z_01mm, &plan->place_z_steps) == XZ_OK)
        && (!needs_rotate
            || (xz_kin_r_01deg_to_steps(cmd->corr_01deg, &plan->r_delta_steps) == XZ_OK));
    return converted ? 0U : XZ_DIAG_CONFIG_INVALID;
}

static void submit_pick(xz_seq_t *s, const xz_cmd_t *cmd, uint32_t seq)
{
    xz_pick_plan_t plan = {0};
    uint32_t reasons = 0U;
    if (!s->config_ok || !s->cfg->bounds_confirmed || !xz_proto_cmd_valid(cmd)) {
        reasons |= XZ_DIAG_CONFIG_INVALID;
    } else {
        reasons |= plan_pick(s, cmd, &plan);
    }
    const bool homed = s->homed && (s->homed_mask == XZ_HOMED_ALL);
    if (!homed) {
        reasons |= XZ_DIAG_NOT_HOMED;
    }
    reasons |= s->faults;
    const bool busy = (s->state != XZ_STATE_READY) || s->pick_active || s->home_active
        || s->estop_input;
    bool reject = busy || (reasons != 0U);
    if (!reject && xz_dedupe_is_duplicate(&s->dedupe, cmd->obj_id, s->now_ms)) {
        reject = true;
    }
    if (reject) {
        ++s->rejected_commands;
        if ((s->plc != NULL) && !s->pick_active) {
            /* A rejected PICK must not leave a latched trigger for a later pick
             * (an in-flight pick keeps ownership of its own trigger). */
            const bool stale_edge = xz_plc_in_consume_edge(s->plc);
            (void)stale_edge;
        }
        emit_command_result(s, cmd, seq, base_status_bits(s) | reasons | XZ_DIAG_REJECTED,
                            NULL, NULL);
        return;
    }
    xz_dedupe_record(&s->dedupe, cmd->obj_id, s->now_ms);
    s->pick_active = true;
    s->pick_cmd = *cmd;
    s->pick_seq = seq;
    s->plan = plan;
    for (uint8_t i = 0U; i < XZ_REPLY_PHASES; ++i) {
        s->phase_flags[i] = 0U;
    }
    enter_state(s, s->cfg->require_plc_trigger ? XZ_STATE_WAIT_PLC : XZ_STATE_MOVE_X_PICK);
}

static bool home_allowed(const xz_seq_t *s)
{
    const bool idle_state = (s->state == XZ_STATE_UNHOMED) || (s->state == XZ_STATE_READY)
        || (s->state == XZ_STATE_FAULT);
    return s->config_ok && idle_state && !s->estop_input && !s->pick_active
        && !s->home_active && !any_axis_fault(s);
}

static void submit_home(xz_seq_t *s, const xz_cmd_t *cmd, uint32_t seq)
{
    if (!home_allowed(s)) {
        ++s->rejected_commands;
        emit_status(s, cmd, seq, XZ_DIAG_REJECTED);
        return;
    }
    /* Explicit re-home with healthy hardware is the only fault recovery. */
    s->faults = 0U;
    xz_vacuum_clear_fault(&s->vacuum);
    s->homed = false;
    s->homed_mask = 0U;
    s->home_active = true;
    s->home_cmd = *cmd;
    s->home_seq = seq;
    for (uint8_t i = 0U; i < XZ_REPLY_HOME_AXES; ++i) {
        s->home_result[i] = XZ_HOME_RESULT_NONE;
    }
    enter_state(s, XZ_STATE_HOMING_Z);
}

/* ---- Public API ------------------------------------------------------------- */

xz_err_t xz_seq_init(xz_seq_t *s, const xz_config_t *cfg, const xz_seq_ops_t *ops,
                     xz_plc_in_t *plc, const xz_proto_parser_t *parser, uint32_t now_ms)
{
    if ((s == NULL) || (cfg == NULL) || (ops == NULL)) {
        return XZ_ERR_NULL;
    }
    if ((ops->start_home_z == NULL) || (ops->start_home_x == NULL) || (ops->move_x == NULL)
        || (ops->move_z == NULL) || (ops->move_r == NULL) || (ops->axis_busy == NULL)
        || (ops->axis_fault == NULL) || (ops->abort_all_axes == NULL)
        || (ops->set_vacuum == NULL) || (ops->set_plc_ready == NULL)
        || (ops->emit_reply == NULL)) {
        return XZ_ERR_NULL;
    }
    static const xz_seq_t zero_seq = {0};
    *s = zero_seq;
    s->cfg = cfg;
    s->ops = ops;
    s->plc = plc;
    s->parser = parser;
    s->state = XZ_STATE_BOOT;
    s->state_entry_ms = now_ms;
    s->move_start_ms = now_ms;
    s->now_ms = now_ms;

    bool ok = (xz_config_validate(cfg) == XZ_OK) && (!cfg->require_plc_trigger || (plc != NULL));
    if (!ok || (xz_vacuum_init(&s->vacuum, cfg->vacuum_max_on_ms) != XZ_OK)) {
        ok = false;
        if (xz_vacuum_init(&s->vacuum, XZ_VACUUM_MAX_ON_MS) != XZ_OK) {
            return XZ_ERR_CONFIG; /* unreachable: constant ceiling is valid */
        }
    }
    if (xz_dedupe_init(&s->dedupe, ok ? cfg->dedupe_window_ms : 0U) != XZ_OK) {
        return XZ_ERR_NULL;
    }
    ok = ok && (xz_kin_z_01mm_to_steps(cfg->safe_z_01mm, &s->safe_z_steps) == XZ_OK)
        && (xz_kin_x_01mm_to_steps(cfg->standby_x_01mm, &s->standby_x_steps) == XZ_OK);
    s->config_ok = ok;
    if (!ok) {
        s->faults = XZ_DIAG_CONFIG_INVALID;
    }
    ops->abort_all_axes(ops->ctx);
    ops->set_vacuum(ops->ctx, false);
    ops->set_plc_ready(ops->ctx, false);
    return XZ_OK;
}

void xz_seq_step(xz_seq_t *s, uint32_t now_ms, bool estop_active)
{
    if ((s == NULL) || (s->ops == NULL) || (s->cfg == NULL)) {
        return;
    }
    s->now_ms = now_ms;
    s->estop_input = estop_active;
    xz_dedupe_expire(&s->dedupe, now_ms);
    const bool vacuum_timeout = xz_vacuum_tick(&s->vacuum, now_ms);
    if (estop_active) {
        if (s->state != XZ_STATE_ESTOP) {
            latch_fault(s, XZ_DIAG_ABORTED, XZ_STATE_ESTOP);
        }
    } else if (vacuum_timeout) {
        latch_fault(s, XZ_DIAG_LIMIT_FAULT, XZ_STATE_FAULT);
    } else if ((s->state != XZ_STATE_BOOT) && (s->state != XZ_STATE_FAULT)
               && (s->state != XZ_STATE_ESTOP) && any_axis_fault(s)) {
        latch_fault(s, XZ_DIAG_DRIVER_FAULT, XZ_STATE_FAULT);
    } else {
        /* healthy cycle */
    }
    run_state(s);
    apply_outputs(s);
}

void xz_seq_submit(xz_seq_t *s, const xz_cmd_t *cmd, uint32_t now_ms)
{
    if ((s == NULL) || (s->ops == NULL) || (s->cfg == NULL) || (cmd == NULL)) {
        return;
    }
    s->now_ms = now_ms;
    const uint32_t seq = ++s->command_seq;
    switch (cmd->command_type) {
    case XZ_CMD_PICK:
        submit_pick(s, cmd, seq);
        break;
    case XZ_CMD_STATUS:
        emit_status(s, cmd, seq, 0U);
        break;
    case XZ_CMD_ABORT:
        latch_fault(s, XZ_DIAG_ABORTED, XZ_STATE_FAULT);
        emit_status(s, cmd, seq, 0U);
        break;
    case XZ_CMD_HOME:
        submit_home(s, cmd, seq);
        break;
    default:
        ++s->rejected_commands;
        emit_status(s, cmd, seq, XZ_DIAG_REJECTED | XZ_DIAG_CONFIG_INVALID);
        break;
    }
    apply_outputs(s);
}

void xz_seq_emit_status(xz_seq_t *s, uint32_t now_ms)
{
    if ((s == NULL) || (s->ops == NULL) || (s->cfg == NULL)) {
        return;
    }
    s->now_ms = now_ms;
    emit_status(s, NULL, 0U, 0U);
}

xz_state_t xz_seq_state(const xz_seq_t *s)
{
    return (s != NULL) ? s->state : XZ_STATE_FAULT;
}

bool xz_seq_is_homed(const xz_seq_t *s)
{
    return (s != NULL) && s->homed && (s->homed_mask == XZ_HOMED_ALL);
}

uint32_t xz_seq_faults(const xz_seq_t *s)
{
    return (s != NULL) ? s->faults : XZ_DIAG_CONFIG_INVALID;
}

bool xz_seq_plc_ready(const xz_seq_t *s)
{
    return (s != NULL) && (s->ops != NULL) && seq_plc_ready_level(s);
}
