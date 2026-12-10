#ifndef XZ_BOARD_H
#define XZ_BOARD_H

/*
 * STM32H723ZET6 (BTT SKR Octopus Pro V1.1) board port of XZ-Firmware.
 *
 * Implements the shared Core/ entry points declared in fw_app.h
 * (fw_app_init/poll/tim_irq/usart2_irq/error_handler) plus the HAL
 * HAL_GPIO_EXTI_Callback() E-Stop hook, and binds the pure C11 core
 * (xz_sequencer, xz_protocol, xz_safety_io, xz_watchdog) to the hardware.
 *
 * Vendor headers are included here, BEFORE any xz_*.h: xz_types.h poisons
 * heap identifiers that the HAL/CMSIS/newlib headers still declare.
 * Every macro below may be overridden on the compiler command line.
 */

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wundef"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wcast-qual"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wstrict-prototypes"
#pragma GCC diagnostic ignored "-Wswitch-default"
#pragma GCC diagnostic ignored "-Wswitch-enum"
#endif
#include "main.h" /* IWYU pragma: export */
#include "fw_app.h" /* IWYU pragma: export */
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

/* ---- Discrete safety I/O (Octopus Pro V1.1 wiring) ------------------------ */

/** OMRON PLC "part ready" input: J40 PROBE (PC5), EL357C opto, pull-down. */
#ifndef XZ_PLC_IN_GPIO_Port
#define XZ_PLC_IN_GPIO_Port         GPIOC
#endif
#ifndef XZ_PLC_IN_Pin
#define XZ_PLC_IN_Pin               GPIO_PIN_5
#endif
#ifndef XZ_PLC_IN_GPIO_CLK_ENABLE
#define XZ_PLC_IN_GPIO_CLK_ENABLE() __HAL_RCC_GPIOC_CLK_ENABLE()
#endif
/** 1: input HIGH means "part ready" (opto pulls PC5 up against the pull-down). */
#ifndef XZ_PLC_IN_ACTIVE_HIGH
#define XZ_PLC_IN_ACTIVE_HIGH       1
#endif

/** PLC Ready output: J50 FAN0 (PA8), ES3400 low-side MOSFET. HIGH = Ready. */
#ifndef XZ_PLC_READY_GPIO_Port
#define XZ_PLC_READY_GPIO_Port         GPIOA
#endif
#ifndef XZ_PLC_READY_Pin
#define XZ_PLC_READY_Pin               GPIO_PIN_8
#endif
#ifndef XZ_PLC_READY_GPIO_CLK_ENABLE
#define XZ_PLC_READY_GPIO_CLK_ENABLE() __HAL_RCC_GPIOA_CLK_ENABLE()
#endif

/** Vacuum solenoid output: J51 FAN1 (PE5), ES3400 + SS2FH flyback. HIGH = ON. */
#ifndef XZ_VACUUM_GPIO_Port
#define XZ_VACUUM_GPIO_Port         GPIOE
#endif
#ifndef XZ_VACUUM_Pin
#define XZ_VACUUM_Pin               GPIO_PIN_5
#endif
#ifndef XZ_VACUUM_GPIO_CLK_ENABLE
#define XZ_VACUUM_GPIO_CLK_ENABLE() __HAL_RCC_GPIOE_CLK_ENABLE()
#endif

/* ---- Drive train ------------------------------------------------------------ */

/** Full steps per motor revolution (1.8 deg NEMA17). Microsteps per full step
 *  are derived as XZ_USTEPS_PER_REV / this value (25600 / 200 = 128). */
#ifndef XZ_BOARD_MOTOR_FULLSTEPS
#define XZ_BOARD_MOTOR_FULLSTEPS    200U
#endif

/** TMC2240 GCONF.shaft per axis; chosen so +steps = machine +direction
 *  (X away from the post, Z DOWN, R = positive corr_01deg). */
#ifndef XZ_BOARD_X_INVERT_DIR
#define XZ_BOARD_X_INVERT_DIR       1
#endif
#ifndef XZ_BOARD_Z_INVERT_DIR
#define XZ_BOARD_Z_INVERT_DIR       0
#endif
#ifndef XZ_BOARD_R_INVERT_DIR
#define XZ_BOARD_R_INVERT_DIR       1
#endif

/** Positioning speeds/accelerations (mm/s, mm/s^2; R in deg/s, deg/s^2). */
#ifndef XZ_BOARD_X_SPEED_MM_S
#define XZ_BOARD_X_SPEED_MM_S       100
#endif
#ifndef XZ_BOARD_X_ACCEL_MM_S2
#define XZ_BOARD_X_ACCEL_MM_S2      1000
#endif
#ifndef XZ_BOARD_Z_SPEED_MM_S
#define XZ_BOARD_Z_SPEED_MM_S       15
#endif
#ifndef XZ_BOARD_Z_ACCEL_MM_S2
#define XZ_BOARD_Z_ACCEL_MM_S2      150
#endif
#ifndef XZ_BOARD_R_SPEED_DEG_S
#define XZ_BOARD_R_SPEED_DEG_S      360
#endif
#ifndef XZ_BOARD_R_ACCEL_DEG_S2
#define XZ_BOARD_R_ACCEL_DEG_S2     1200
#endif
#ifndef XZ_BOARD_R_VMIN_DEG_S
#define XZ_BOARD_R_VMIN_DEG_S       15
#endif
#ifndef XZ_BOARD_R_RUN_CURRENT_MA
#define XZ_BOARD_R_RUN_CURRENT_MA   1000U
#endif

/* ---- StallGuard4 homing ----------------------------------------------------- */

/** 1: seek MIN then MAX and calibrate the travel against the measured span;
 *  0: seek the MIN (home) end only and use the nominal span. Z defaults to
 *  single-end so the nozzle is never driven into the conveyor. */
#ifndef XZ_BOARD_X_HOME_TWO_END
#define XZ_BOARD_X_HOME_TWO_END     1
#endif
#ifndef XZ_BOARD_Z_HOME_TWO_END
#define XZ_BOARD_Z_HOME_TWO_END     0
#endif
/** Two-end homing: |measured - nominal span| above this fails homing (0.1 mm). */
#ifndef XZ_BOARD_HOME_SPAN_TOL_01MM
#define XZ_BOARD_HOME_SPAN_TOL_01MM 50
#endif
/** Seek travel allowance beyond the nominal span before declaring no stall (mm). */
#ifndef XZ_BOARD_SEEK_EXTRA_MM
#define XZ_BOARD_SEEK_EXTRA_MM      20
#endif
/** Standstill after the final retract before the encoder reference is taken. */
#ifndef XZ_BOARD_REF_SETTLE_MS
#define XZ_BOARD_REF_SETTLE_MS      50U
#endif

/* ---- Service periods ---------------------------------------------------------- */

#ifndef XZ_BOARD_ENC_PERIOD_MS
#define XZ_BOARD_ENC_PERIOD_MS      2U
#endif
#ifndef XZ_BOARD_ENC_HEALTH_MS
#define XZ_BOARD_ENC_HEALTH_MS      100U
#endif
/** No fresh AS5600 sample for this long: continuity lost, watchdog disarmed. */
#ifndef XZ_BOARD_ENC_STALE_MS
#define XZ_BOARD_ENC_STALE_MS       50U
#endif
#ifndef XZ_BOARD_TMC_HEALTH_MS
#define XZ_BOARD_TMC_HEALTH_MS      20U
#endif
#ifndef XZ_BOARD_TMC_PROBE_MS
#define XZ_BOARD_TMC_PROBE_MS       500U
#endif
/** Liveness supervisor cycle deadline (must stay well below the ~1 s IWDG1). */
#ifndef XZ_BOARD_WDG_DEADLINE_MS
#define XZ_BOARD_WDG_DEADLINE_MS    250U
#endif
/** Bounded wait for a complete reply frame to enter the CDC TX FIFO. */
#ifndef XZ_BOARD_USB_TX_TIMEOUT_MS
#define XZ_BOARD_USB_TX_TIMEOUT_MS  2U
#endif
/** Periodic RTT Ch 0 NDJSON status line period (ms; 0 disables periodic stat). */
#ifndef XZ_BOARD_RTT_STAT_MS
#define XZ_BOARD_RTT_STAT_MS        1000U
#endif

/* ---- NVIC priorities (lower = more urgent) ------------------------------------ */

#define XZ_BOARD_IRQ_PRIO_TIM23     0U  /* R step timer */
#define XZ_BOARD_IRQ_PRIO_TIM5      1U  /* X step timer */
#define XZ_BOARD_IRQ_PRIO_TIM2      2U  /* Z step timer */
#define XZ_BOARD_IRQ_PRIO_ESTOP     3U  /* PG15 E-Stop EXTI15_10 */

#endif /* XZ_BOARD_H */
