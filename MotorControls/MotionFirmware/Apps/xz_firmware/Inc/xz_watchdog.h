#ifndef XZ_WATCHDOG_H
#define XZ_WATCHDOG_H

/*
 * Liveness supervisor gating the IWDG1 kick. Each periodic subsystem reports
 * its bit once per cycle; the main superloop calls xz_wdg_should_kick() and
 * kicks IWDG1 only when it returns true. If a cycle exceeds deadline_ms
 * without every required bit, starvation latches permanently so the hardware
 * watchdog resets the MCU. Main-loop context only; never call from an ISR.
 */

#include "xz_types.h"

#define XZ_WDG_BIT_SEQ      (UINT32_C(1) << 0U)  /**< Sequencer step ran. */
#define XZ_WDG_BIT_ENCODER  (UINT32_C(1) << 1U)  /**< Encoder sampling ran. */
#define XZ_WDG_BIT_PLC      (UINT32_C(1) << 2U)  /**< PLC input sampling ran. */
#define XZ_WDG_BIT_COMMS    (UINT32_C(1) << 3U)  /**< Host link serviced. */
#define XZ_WDG_ALL_MASK     (XZ_WDG_BIT_SEQ | XZ_WDG_BIT_ENCODER | XZ_WDG_BIT_PLC | XZ_WDG_BIT_COMMS)

typedef struct {
    uint32_t required_mask;
    uint32_t seen_mask;
    uint32_t cycle_start_ms;
    uint32_t deadline_ms;
    uint32_t kicks;
    bool starved;           /**< Latched: never kick again. */
} xz_wdg_t;

/** required_mask must be a nonzero subset of XZ_WDG_ALL_MASK; deadline nonzero. */
XZ_NODISCARD xz_err_t xz_wdg_init(xz_wdg_t *w, uint32_t required_mask,
                                  uint32_t deadline_ms, uint32_t now_ms);
/** Record that the subsystem(s) in bits ran this cycle; unknown bits ignored. */
void xz_wdg_report(xz_wdg_t *w, uint32_t bits);
/**
 * True exactly when every required bit was reported and the cycle deadline has
 * not elapsed. The deadline is evaluated first at each call: a call at or after
 * cycle_start + deadline_ms latches starvation (and returns false) even if all
 * bits are present. A true result starts the next cycle; once latched, returns
 * false forever.
 */
XZ_NODISCARD bool xz_wdg_should_kick(xz_wdg_t *w, uint32_t now_ms);
/** Latched starvation flag (for diagnostics before reset). */
bool xz_wdg_starved(const xz_wdg_t *w);

#endif /* XZ_WATCHDOG_H */
