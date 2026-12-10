#include "xz_watchdog.h"

#include "xz_config.h"

xz_err_t xz_wdg_init(xz_wdg_t *w, uint32_t required_mask, uint32_t deadline_ms, uint32_t now_ms)
{
    if (w == NULL) {
        return XZ_ERR_NULL;
    }
    if ((required_mask == 0U) || ((required_mask & ~XZ_WDG_ALL_MASK) != 0U)
        || (deadline_ms == 0U) || (deadline_ms > XZ_TIMEOUT_MAX_MS)) {
        return XZ_ERR_RANGE;
    }
    *w = (xz_wdg_t){
        .required_mask = required_mask,
        .deadline_ms = deadline_ms,
        .cycle_start_ms = now_ms,
    };
    return XZ_OK;
}

void xz_wdg_report(xz_wdg_t *w, uint32_t bits)
{
    if (w != NULL) {
        w->seen_mask |= (bits & w->required_mask);
    }
}

bool xz_wdg_should_kick(xz_wdg_t *w, uint32_t now_ms)
{
    if ((w == NULL) || w->starved) {
        return false;
    }
    const bool late = (uint32_t)(now_ms - w->cycle_start_ms) >= w->deadline_ms;
    if (late) {
        /* Deadline passed before every subsystem proved liveness. */
        w->starved = true;
        return false;
    }
    if ((w->seen_mask & w->required_mask) != w->required_mask) {
        return false;
    }
    w->seen_mask = 0U;
    w->cycle_start_ms = now_ms;
    ++w->kicks;
    return true;
}

bool xz_wdg_starved(const xz_wdg_t *w)
{
    return (w == NULL) || w->starved;
}
