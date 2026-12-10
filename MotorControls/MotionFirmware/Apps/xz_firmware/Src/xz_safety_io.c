#include "xz_safety_io.h"

#include "xz_config.h"

/* ---- PLC input ------------------------------------------------------------ */

xz_err_t xz_plc_in_init(xz_plc_in_t *plc, uint32_t debounce_ms,
                        uint32_t stuck_high_ms, uint32_t now_ms)
{
    if (plc == NULL) {
        return XZ_ERR_NULL;
    }
    if ((debounce_ms < XZ_PLC_DEBOUNCE_MIN_MS) || (debounce_ms > XZ_PLC_DEBOUNCE_MAX_MS)
        || (stuck_high_ms <= debounce_ms) || (stuck_high_ms > XZ_TIMEOUT_MAX_MS)) {
        return XZ_ERR_RANGE;
    }
    /* The level is unknown until debounced: start a pending measurement of
     * the (assumed inactive) line so a quiet input arms after debounce_ms. */
    *plc = (xz_plc_in_t){
        .debounce_ms = debounce_ms,
        .stuck_high_ms = stuck_high_ms,
        .raw_change_ms = now_ms,
        .raw_pending = true,
    };
    return XZ_OK;
}

void xz_plc_in_sample(xz_plc_in_t *plc, bool raw_active, uint32_t now_ms)
{
    if (plc == NULL) {
        return;
    }
    if (raw_active != plc->raw) {
        plc->raw = raw_active;
        plc->raw_change_ms = now_ms;
        if (plc->stable_known && (raw_active == plc->stable)) {
            if (plc->raw_pending) {
                ++plc->glitch_count; /* returned before qualifying */
            }
            plc->raw_pending = false;
        } else {
            plc->raw_pending = true;
        }
    }
    if (plc->raw_pending && ((uint32_t)(now_ms - plc->raw_change_ms) >= plc->debounce_ms)) {
        plc->raw_pending = false;
        plc->stable = plc->raw;
        plc->stable_known = true;
        if (plc->stable) {
            plc->active_since_ms = now_ms;
            if (plc->armed) {
                plc->edge_latched = true;
                ++plc->edge_count;
            }
        } else {
            plc->armed = true;
            plc->stuck_high = false;
        }
    }
    if (plc->stable_known && plc->stable
        && ((uint32_t)(now_ms - plc->active_since_ms) >= plc->stuck_high_ms)) {
        plc->stuck_high = true;
    }
}

bool xz_plc_in_level(const xz_plc_in_t *plc)
{
    return (plc != NULL) && plc->stable_known && plc->stable;
}

bool xz_plc_in_consume_edge(xz_plc_in_t *plc)
{
    if (plc == NULL) {
        return false;
    }
    const bool edge = plc->edge_latched;
    plc->edge_latched = false;
    return edge;
}

bool xz_plc_in_stuck_high(const xz_plc_in_t *plc)
{
    return (plc != NULL) && plc->stuck_high;
}

/* ---- Vacuum ---------------------------------------------------------------- */

xz_err_t xz_vacuum_init(xz_vacuum_t *vac, uint32_t max_on_ms)
{
    if (vac == NULL) {
        return XZ_ERR_NULL;
    }
    if ((max_on_ms == 0U) || (max_on_ms > XZ_VACUUM_MAX_ON_MS)) {
        return XZ_ERR_RANGE;
    }
    *vac = (xz_vacuum_t){.max_on_ms = max_on_ms};
    return XZ_OK;
}

xz_err_t xz_vacuum_request(xz_vacuum_t *vac, bool on, uint32_t now_ms)
{
    if (vac == NULL) {
        return XZ_ERR_NULL;
    }
    if (!on) {
        vac->on = false;
        return XZ_OK;
    }
    if (vac->timed_out) {
        vac->on = false;
        return XZ_ERR_FAULT;
    }
    if (!vac->on) {
        /* Repeated ON requests never extend the ceiling. */
        vac->on = true;
        vac->on_since_ms = now_ms;
    }
    return XZ_OK;
}

bool xz_vacuum_tick(xz_vacuum_t *vac, uint32_t now_ms)
{
    if ((vac == NULL) || !vac->on) {
        return false;
    }
    if ((uint32_t)(now_ms - vac->on_since_ms) < vac->max_on_ms) {
        return false;
    }
    vac->on = false;
    vac->timed_out = true;
    ++vac->timeout_count;
    return true;
}

void xz_vacuum_force_off(xz_vacuum_t *vac)
{
    if (vac != NULL) {
        vac->on = false;
    }
}

bool xz_vacuum_output(const xz_vacuum_t *vac)
{
    return (vac != NULL) && vac->on && !vac->timed_out;
}

bool xz_vacuum_timed_out(const xz_vacuum_t *vac)
{
    return (vac != NULL) && vac->timed_out;
}

void xz_vacuum_clear_fault(xz_vacuum_t *vac)
{
    if (vac != NULL) {
        vac->on = false;
        vac->timed_out = false;
    }
}

/* ---- PLC Ready ------------------------------------------------------------ */

bool xz_plc_ready_compute(const xz_plc_ready_inputs_t *in)
{
    if (in == NULL) {
        return false;
    }
    return in->homed && in->state_ready && !in->faulted && !in->estop_active
        && !in->pick_in_progress;
}
