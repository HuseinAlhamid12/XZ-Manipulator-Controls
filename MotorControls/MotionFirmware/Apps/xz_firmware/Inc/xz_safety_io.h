#ifndef XZ_SAFETY_IO_H
#define XZ_SAFETY_IO_H

/*
 * Pure logic for the safety-relevant discrete I/O:
 *   - PC5 (J40 PROBE) OMRON PLC "part in position" input debouncer,
 *   - PE5 (FAN1) vacuum solenoid controller with a hard ON ceiling,
 *   - PA8 (FAN0) fail-safe PLC Ready output predicate.
 * The board layer samples/drives the pins; nothing here touches hardware.
 * All functions run in the main superloop context only (not ISR-safe).
 */

#include "xz_types.h"

/* ---- PLC input (PC5) ------------------------------------------------------ */

/**
 * Debounced, edge-latched PLC trigger.
 * A raw level must hold for debounce_ms before it becomes the stable level,
 * so shorter glitches are rejected (and counted). A rising stable edge latches
 * only after a stable INACTIVE level was observed first: an input already
 * active at boot never fabricates a trigger. The latch persists until
 * xz_plc_in_consume_edge(). A stable ACTIVE level lasting stuck_high_ms sets
 * the stuck_high diagnostic until the input returns inactive.
 */
typedef struct {
    uint32_t debounce_ms;
    uint32_t stuck_high_ms;
    uint32_t raw_change_ms;   /**< Time of the last raw level change. */
    uint32_t active_since_ms; /**< Time the stable level became active. */
    uint32_t glitch_count;    /**< Raw pulses shorter than debounce_ms. */
    uint32_t edge_count;      /**< Accepted rising stable edges. */
    bool raw;                 /**< Last raw sample. */
    bool raw_pending;         /**< Raw differs from stable, debounce running. */
    bool stable;              /**< Debounced level (valid once stable_known). */
    bool stable_known;        /**< A level has been debounced since init. */
    bool armed;               /**< Stable inactive seen; rising edge may latch. */
    bool edge_latched;
    bool stuck_high;
} xz_plc_in_t;

/** Initialize; debounce_ms must be 5..10 and stuck_high_ms > debounce_ms. */
XZ_NODISCARD xz_err_t xz_plc_in_init(xz_plc_in_t *plc, uint32_t debounce_ms,
                                     uint32_t stuck_high_ms, uint32_t now_ms);
/** Feed one raw sample (true = input active). Call at >= 1 kHz. */
void xz_plc_in_sample(xz_plc_in_t *plc, bool raw_active, uint32_t now_ms);
/** Debounced level; false until a level has been debounced. */
bool xz_plc_in_level(const xz_plc_in_t *plc);
/** Return and clear the latched rising edge. */
XZ_NODISCARD bool xz_plc_in_consume_edge(xz_plc_in_t *plc);
/** True while the input has been stable-active for >= stuck_high_ms. */
bool xz_plc_in_stuck_high(const xz_plc_in_t *plc);

/* ---- Vacuum solenoid (PE5) ----------------------------------------------- */

/**
 * Vacuum ON request tracker with a hard maximum ON time. A timeout forces the
 * output off and latches timed_out; further ON requests are refused until
 * xz_vacuum_clear_fault().
 */
typedef struct {
    uint32_t max_on_ms;
    uint32_t on_since_ms;
    uint32_t timeout_count;
    bool on;
    bool timed_out;
} xz_vacuum_t;

/** Initialize OFF; max_on_ms must be 1..XZ_VACUUM_MAX_ON_MS. */
XZ_NODISCARD xz_err_t xz_vacuum_init(xz_vacuum_t *vac, uint32_t max_on_ms);
/** Request ON/OFF. ON while timed_out returns XZ_ERR_FAULT and stays OFF. */
XZ_NODISCARD xz_err_t xz_vacuum_request(xz_vacuum_t *vac, bool on, uint32_t now_ms);
/** Enforce the ceiling; returns true exactly once, when the timeout trips. */
XZ_NODISCARD bool xz_vacuum_tick(xz_vacuum_t *vac, uint32_t now_ms);
/** Immediately de-energize (fault, abort, E-Stop). Does not clear timed_out. */
void xz_vacuum_force_off(xz_vacuum_t *vac);
/** Commanded solenoid level (true = energized). */
bool xz_vacuum_output(const xz_vacuum_t *vac);
/** True while a max-ON timeout fault is latched. */
bool xz_vacuum_timed_out(const xz_vacuum_t *vac);
/** Clear the latched timeout; output remains OFF. */
void xz_vacuum_clear_fault(xz_vacuum_t *vac);

/* ---- PLC Ready output (PA8) ---------------------------------------------- */

/** Facts the Ready output depends on; every field must be filled. */
typedef struct {
    bool homed;
    bool state_ready;       /**< Sequencer is exactly in XZ_STATE_READY. */
    bool faulted;
    bool estop_active;
    bool pick_in_progress;  /**< Includes homing and any accepted command. */
} xz_plc_ready_inputs_t;

/**
 * Fail-safe Ready predicate: true ONLY when homed, in READY, not faulted,
 * not in E-Stop and not executing; false for NULL input.
 */
bool xz_plc_ready_compute(const xz_plc_ready_inputs_t *in);

#endif /* XZ_SAFETY_IO_H */
