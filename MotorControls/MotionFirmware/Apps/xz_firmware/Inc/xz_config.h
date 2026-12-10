#ifndef XZ_CONFIG_H
#define XZ_CONFIG_H

/*
 * Physical constants and the runtime configuration of the XZ manipulator.
 * Units: positions in 0.1 mm (_01mm) machine coordinates measured from the
 * homing origin; Z increases DOWNWARD (Z home switch at the top); angles in
 * 0.1 degree (_01deg); times in milliseconds (_ms).
 *
 * Every default below is overridable at build time (-DXZ_DEFAULT_...). The
 * defaults are deliberately inert: bounds are NOT confirmed (all PICKs are
 * rejected), dry_run is ON (no vacuum, Z never descends below safe_z), and
 * every pick/place position collapses to the safe standby pose until the
 * machine is calibrated.
 */

#include "xz_types.h"

/* ---- Drive train (verified assembly, Dec 10) ---------------------------- */
#define XZ_USTEPS_PER_REV           25600U  /* TMC2240 128 usteps x 200 full steps */
#define XZ_X_LEAD_01MM_PER_REV      400U    /* GT2 belt, 40 mm/rev */
#define XZ_Z_LEAD_01MM_PER_REV      80U     /* T8x8 leadscrew, 8 mm/rev */
#define XZ_X_STEPS_PER_01MM         64      /* 25600 / 400 */
#define XZ_Z_STEPS_PER_01MM         320     /* 25600 / 80 */
#define XZ_R_01DEG_PER_REV          3600    /* 20T:20T spur gear, 1:1 */
#define XZ_R_STEPS_NUM              64      /* 25600 / 3600 reduced: 64 / 9 */
#define XZ_R_STEPS_DEN              9
#define XZ_R_HALF_TURN_01DEG        1800

_Static_assert((XZ_USTEPS_PER_REV / XZ_X_LEAD_01MM_PER_REV) == (uint32_t)XZ_X_STEPS_PER_01MM
                   && (XZ_USTEPS_PER_REV % XZ_X_LEAD_01MM_PER_REV) == 0U,
               "X steps per 0.1 mm must be exact");
_Static_assert((XZ_USTEPS_PER_REV / XZ_Z_LEAD_01MM_PER_REV) == (uint32_t)XZ_Z_STEPS_PER_01MM
                   && (XZ_USTEPS_PER_REV % XZ_Z_LEAD_01MM_PER_REV) == 0U,
               "Z steps per 0.1 mm must be exact");
_Static_assert(((uint32_t)XZ_R_STEPS_NUM * (uint32_t)XZ_R_01DEG_PER_REV)
                   == (XZ_USTEPS_PER_REV * (uint32_t)XZ_R_STEPS_DEN),
               "R ratio 64/9 must equal 25600 usteps per 3600 0.1deg");

/* ---- Mechanical envelope ------------------------------------------------- */
#define XZ_X_HOME_SPAN_01MM         2240    /* measured X home-to-hard-stop span */
#define XZ_Z_HOME_SPAN_01MM         936     /* measured 93.65 mm, rounded down */

/* ---- Hard safety ceilings (configuration may only be stricter) ----------- */
#define XZ_VACUUM_MAX_ON_MS         15000U
#define XZ_PLC_DEBOUNCE_MIN_MS      5U
#define XZ_PLC_DEBOUNCE_MAX_MS      10U
#define XZ_FRAME_TIMEOUT_MAX_MS     1000U
#define XZ_DEDUPE_WINDOW_MAX_MS     600000U
#define XZ_TIMEOUT_MAX_MS           0x7FFFFFFFU /* keep wrap-safe comparisons valid */

/* ---- Build-time overridable defaults ------------------------------------- */
#ifndef XZ_DEFAULT_CONFIG_ID
#define XZ_DEFAULT_CONFIG_ID                1
#endif
#ifndef XZ_DEFAULT_BOUNDS_CONFIRMED
#define XZ_DEFAULT_BOUNDS_CONFIRMED         0
#endif
#ifndef XZ_DEFAULT_DRY_RUN
#define XZ_DEFAULT_DRY_RUN                  1
#endif
#ifndef XZ_DEFAULT_REQUIRE_PLC_TRIGGER
#define XZ_DEFAULT_REQUIRE_PLC_TRIGGER      1
#endif
#ifndef XZ_DEFAULT_X_MIN_01MM
#define XZ_DEFAULT_X_MIN_01MM               100
#endif
#ifndef XZ_DEFAULT_X_MAX_01MM
#define XZ_DEFAULT_X_MAX_01MM               2139
#endif
#ifndef XZ_DEFAULT_Z_MIN_01MM
#define XZ_DEFAULT_Z_MIN_01MM               50
#endif
#ifndef XZ_DEFAULT_Z_MAX_01MM
#define XZ_DEFAULT_Z_MAX_01MM               886
#endif
#ifndef XZ_DEFAULT_SAFE_Z_01MM
#define XZ_DEFAULT_SAFE_Z_01MM              XZ_DEFAULT_Z_MIN_01MM
#endif
#ifndef XZ_DEFAULT_PICK_DEPTH_01MM
#define XZ_DEFAULT_PICK_DEPTH_01MM          XZ_DEFAULT_SAFE_Z_01MM
#endif
#ifndef XZ_DEFAULT_PLACE_Z_01MM
#define XZ_DEFAULT_PLACE_Z_01MM             XZ_DEFAULT_SAFE_Z_01MM
#endif
#ifndef XZ_DEFAULT_STANDBY_X_01MM
#define XZ_DEFAULT_STANDBY_X_01MM           XZ_DEFAULT_X_MIN_01MM
#endif
#ifndef XZ_DEFAULT_PLACE_PASS_X_01MM
#define XZ_DEFAULT_PLACE_PASS_X_01MM        XZ_DEFAULT_STANDBY_X_01MM
#endif
#ifndef XZ_DEFAULT_PLACE_REJECT_X_01MM
#define XZ_DEFAULT_PLACE_REJECT_X_01MM      XZ_DEFAULT_STANDBY_X_01MM
#endif
#ifndef XZ_DEFAULT_VACUUM_GRIP_DWELL_MS
#define XZ_DEFAULT_VACUUM_GRIP_DWELL_MS     150U
#endif
#ifndef XZ_DEFAULT_VACUUM_RELEASE_DWELL_MS
#define XZ_DEFAULT_VACUUM_RELEASE_DWELL_MS  100U
#endif
#ifndef XZ_DEFAULT_VACUUM_MAX_ON_MS
#define XZ_DEFAULT_VACUUM_MAX_ON_MS         XZ_VACUUM_MAX_ON_MS
#endif
#ifndef XZ_DEFAULT_PLC_DEBOUNCE_MS
#define XZ_DEFAULT_PLC_DEBOUNCE_MS          8U
#endif
#ifndef XZ_DEFAULT_PLC_TRIGGER_TIMEOUT_MS
#define XZ_DEFAULT_PLC_TRIGGER_TIMEOUT_MS   10000U
#endif
#ifndef XZ_DEFAULT_PLC_STUCK_HIGH_MS
#define XZ_DEFAULT_PLC_STUCK_HIGH_MS        5000U
#endif
#ifndef XZ_DEFAULT_FRAME_TIMEOUT_MS
#define XZ_DEFAULT_FRAME_TIMEOUT_MS         20U
#endif
#ifndef XZ_DEFAULT_DEDUPE_WINDOW_MS
#define XZ_DEFAULT_DEDUPE_WINDOW_MS         2000U
#endif
#ifndef XZ_DEFAULT_MOVE_TIMEOUT_MS
#define XZ_DEFAULT_MOVE_TIMEOUT_MS          10000U
#endif
#ifndef XZ_DEFAULT_HOME_TIMEOUT_MS
#define XZ_DEFAULT_HOME_TIMEOUT_MS          40000U
#endif

/** Runtime configuration; validate with xz_config_validate() before use. */
typedef struct {
    uint8_t config_id;            /**< Echoed in every reply record; nonzero. */
    bool bounds_confirmed;        /**< Calibration sign-off; PICK rejected while false. */
    bool dry_run;                 /**< No vacuum, Z holds at safe_z_01mm. */
    bool require_plc_trigger;     /**< Gate each PICK on a debounced PC5 edge. */

    int32_t x_min_01mm;           /**< X soft limits (inclusive). */
    int32_t x_max_01mm;
    int32_t z_min_01mm;           /**< Z soft limits (inclusive, Z down positive). */
    int32_t z_max_01mm;

    int32_t safe_z_01mm;          /**< Travel height for every X/R move. */
    int32_t pick_depth_01mm;      /**< Z at which the nozzle grips the part. */
    int32_t place_z_01mm;         /**< Z at which the part is released into a bin. */
    int32_t place_pass_x_01mm;    /**< X of the pass (good / re-oriented) bin. */
    int32_t place_reject_x_01mm;  /**< X of the reject bin. */
    int32_t standby_x_01mm;       /**< X parked position while READY. */

    uint32_t vacuum_grip_dwell_ms;     /**< Dwell after energizing vacuum. */
    uint32_t vacuum_release_dwell_ms;  /**< Dwell after de-energizing vacuum. */
    uint32_t vacuum_max_on_ms;         /**< Hard ON ceiling, <= XZ_VACUUM_MAX_ON_MS. */

    uint32_t plc_debounce_ms;          /**< PC5 debounce, 5..10 ms. */
    uint32_t plc_trigger_timeout_ms;   /**< WAIT_PLC give-up time. */
    uint32_t plc_stuck_high_ms;        /**< PC5 continuously active => diagnostic. */

    uint32_t frame_interbyte_timeout_ms; /**< Partial host frame discarded after this gap. */
    uint32_t dedupe_window_ms;           /**< Duplicate PICK obj_id window; 0 disables. */

    uint32_t move_timeout_ms;          /**< Per motion command completion budget. */
    uint32_t home_timeout_ms;          /**< Per homing axis completion budget. */
} xz_config_t;

/** Fill *cfg with the inert build-time defaults. */
XZ_NODISCARD xz_err_t xz_config_set_defaults(xz_config_t *cfg);

/** Check every field against the mechanical envelope and safety ceilings. */
XZ_NODISCARD xz_err_t xz_config_validate(const xz_config_t *cfg);

#endif /* XZ_CONFIG_H */
