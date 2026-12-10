/**
 * @file    app.c
 * @brief   MotionFirmware application (see app.h).
 *
 * Main loop services (1 ms tick):
 *   encoder_poll        every 2 ms   AS5600 RAW ANGLE -> multi-turn counts
 *   axis_ctrl_step      every 1 ms   per-axis homing/cycle state machines
 *   driver probe        every 500 ms bring up TMC2240s that are not configured
 *   driver health       every 25 ms  DRV_STATUS / SPI status (round robin)
 *   driver ADC          every 1 s    chip temperature and VM
 *   sequencer           every 1 ms   homing order, cycle start, fault fan-out
 *   telemetry, LED, button, console commands
 */
#include "app.h"

#include "app_config.h"
#include "as5600_lut.h"
#include "as5600_lut_store.h"
#include "as5600_stm32_flash.h"
#include "axis_ctrl.h"
#include "axis_hw.h"
#include "cmd_parse.h"
#include "console.h"
#include "encoder.h"
#include "main.h"
#include "motion_profile.h"
#include "stepgen.h"
#include "SEGGER_RTT.h"
#include "tmc_axis.h"

#include <stdio.h>
#include <string.h>

#define FW_NAME "MotionFirmware"
#define FW_VERSION "2.0.0"

/* Rotation (Theta) motor on MOTOR2_1 (TMC2240 #2, 1.8 deg/step x 16 = 3200
 * usteps/rev) */
#define ROT_DRIVER_ID 2U
#define ROT_USTEPS_PER_REV 3200.0f
#define ROT_USTEPS_PER_DEG                                                     \
  (ROT_USTEPS_PER_REV / 360.0f) /* 8.888889 usteps/deg */
#define ROT_DEG_PER_USTEP (360.0f / ROT_USTEPS_PER_REV) /* 0.1125 deg/ustep */
#define ROT_DEFAULT_DEG_S 360.0f
#define ROT_DEFAULT_ACCEL_DEG 1200.0f
#define ROT_VMIN_DEG_S 15.0f
#define ROT_RUN_CURRENT_MA 1000U
#define ROT_STEALTH_MAX_DEG_S 120.0f

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c4;
extern SPI_HandleTypeDef hspi1;
extern UART_HandleTypeDef huart2;

typedef enum {
  SYS_WAIT_DRIVERS = 0, /* no TMC2240 answered yet (VM off?) */
  SYS_IDLE,             /* drivers ready, not running */
  SYS_HOMING,           /* sequential StallGuard4 homing */
  SYS_RUNNING,          /* axes cycling */
  SYS_PAUSED,           /* homed, holding position */
  SYS_FAULT
} sys_state_t;

static const char *const k_sys_names[] = {"WAIT-DRIVERS", "IDLE",   "HOMING",
                                          "RUNNING",      "PAUSED", "FAULT"};

static sys_state_t g_sys;
static axis_cycle_mode_t g_mode = APP_DEFAULT_CYCLE_MODE;
static uint8_t g_log_level = APP_LOG_LEVEL_DEFAULT;
static bool g_cycle_after_home;
static bool g_home_single;
static bool g_home_pending[APP_AXIS_COUNT];
static bool g_autostart_done;
static bool g_usb_was_connected;
static cmd_linebuf_t g_line;
static const uint8_t k_home_order[APP_AXIS_COUNT] = APP_HOME_ORDER;

static uint32_t g_last_tick;
static uint32_t g_t_enc;
static uint32_t g_t_enc_diag;
static uint32_t g_t_probe;

/* High-speed 500-1000 Hz RTT Channel 1 unified telemetry stream (decoupled from UART). */
#define RTT_CH1_INDEX 1U
#define RTT_CH1_BUF_SIZE 32768U
static char g_rtt_ch1_buf[RTT_CH1_BUF_SIZE];
static bool g_rtt_stream_en;
static uint32_t g_rtt_period_ms = APP_ENCODER_PERIOD_MS;
static uint32_t g_t_rtt;
static uint32_t g_rtt_last_cyc;
static uint64_t g_rtt_elapsed_us;
static uint32_t g_rtt_frames_ok;
static uint32_t g_rtt_frames_drop;
static uint32_t g_t_health;
static uint32_t g_t_adc;
static uint32_t g_t_status;
static uint32_t g_t_trace;
static uint8_t g_health_rr;
static uint8_t g_adc_rr;
static uint32_t g_probe_fail[APP_AXIS_COUNT];
static uint32_t g_probe_fail_m2;
static bool g_warned[TMC_AXIS_MAX];
static bool g_enc_was_ok[APP_AXIS_COUNT];
static bool g_temp_warned[APP_AXIS_COUNT];

/* Rotation (Theta / MOTOR2_1) non-blocking state machine (TIM23 stepgen) */
typedef enum {
  ROT_ST_IDLE = 0,
  ROT_ST_ENERGIZE,
  ROT_ST_MOVING,
  ROT_ST_SETTLE
} rot_state_t;

static rot_state_t g_rot_state;
static int32_t g_rot_pos_steps;
static bool g_rot_enabled;
static uint16_t g_rot_last_mscnt;
static uint32_t g_rot_moves;
static uint32_t g_rot_t_state;
static uint32_t g_rot_t0_ms;
static float g_rot_target_deg;
static float g_rot_actual_target_deg;
static float g_rot_quant_err_deg;
static int32_t g_rot_target_steps;
static int32_t g_rot_delta_steps;
static float g_rot_vmax;
static float g_rot_accel;
static uint16_t g_rot_mscnt_start;

static bool g_btn_raw;
static bool g_btn_stable;
static bool g_btn_long;
static uint32_t g_btn_t_change;
static uint32_t g_btn_t_press;

/* ------------------------------------------------------------------------ */
/* Helpers                                                                  */
/* ------------------------------------------------------------------------ */

#define LOG(...) axis_hw_log(__VA_ARGS__)

static char axis_name(uint8_t ax) { return axis_ctrl_cfg(ax)->name; }

static bool axis_present(uint8_t ax) {
  return axis_ctrl_status(ax)->state != AX_ST_DISABLED;
}

static void set_sys(sys_state_t s) {
  if (s != g_sys) {
    g_sys = s;
    LOG("[SYS] %s", k_sys_names[s]);
  }
}

static int parse_axis(const char *s) {
  uint8_t ax;

  if ((s == NULL) || (s[0] == '\0') || (s[1] != '\0')) {
    return -1;
  }
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const char n = axis_name(ax);
    if ((s[0] == n) || (s[0] == (char)(n - 'A' + 'a'))) {
      return (int)ax;
    }
  }
  return -1;
}

static void print_c10(char *buf, size_t n, int16_t c10) {
  const int a = (c10 < 0) ? -c10 : c10;

  (void)snprintf(buf, n, "%s%d.%dC", (c10 < 0) ? "-" : "", a / 10, a % 10);
}

static void print_axis_status(uint8_t ax) {
  const axis_status_t *st = axis_ctrl_status(ax);
  const axis_cfg_t *cfg = axis_ctrl_cfg(ax);
  const tmc_axis_info_t *ti = tmc_axis_info(ax);
  const encoder_info_t *ei = encoder_info(ax);
  const float spm = cfg->steps_per_mm;
  const bool seeking =
      (st->state == AX_ST_HOME_BACKOFF) || (st->state == AX_ST_HOME_SEEK1) ||
      (st->state == AX_ST_HOME_SEEK2) || (st->state == AX_ST_BOUNCE_SEEK) ||
      (st->state == AX_ST_JOG);
  char enc[48];
  char drv[48];
  char temp[12];

  if (st->enc_ok && st->enc_valid) {
    (void)snprintf(enc, sizeof(enc), "enc %8.2f (err %+.2f)",
                   (double)((float)st->enc_pos_steps / spm),
                   (double)((float)st->follow_err / spm));
  } else if ((ei != NULL) && ei->healthy) {
    (void)snprintf(enc, sizeof(enc), "enc raw %4u", (unsigned)ei->raw);
  } else {
    (void)snprintf(enc, sizeof(enc), "enc %s",
                   (ei != NULL) ? encoder_result_name(ei->last_result) : "n/a");
  }
  if ((ti != NULL) && ti->configured) {
    print_c10(temp, sizeof(temp), ti->temp_c10);
    (void)snprintf(drv, sizeof(drv), "SG %3u CS %2u %s",
                   seeking ? (unsigned)st->sg : (unsigned)ti->sg_result,
                   (unsigned)ti->cs_actual, ti->adc_valid ? temp : "");
  } else {
    (void)snprintf(drv, sizeof(drv), "driver off");
  }
  console_printf(
      "  %c %-14s pos%s %8.2f mm  v %+7.1f mm/s  %s  %s  cyc %lu\r\n",
      cfg->name, axis_ctrl_state_name(st->state), st->homed ? " " : "?",
      (double)((float)st->pos_steps / spm), (double)(st->speed_steps_s / spm),
      enc, drv, (unsigned long)st->cycles);
}

static void print_rot_status(void) {
  const tmc_axis_info_t *ti = tmc_axis_info(ROT_DRIVER_ID);
  char temp[12];
  char drv[48];

  if ((ti != NULL) && ti->configured) {
    print_c10(temp, sizeof(temp), ti->temp_c10);
    (void)snprintf(drv, sizeof(drv), "SG %3u CS %2u %s",
                   (unsigned)ti->sg_result, (unsigned)ti->cs_actual,
                   ti->adc_valid ? temp : "");
  } else {
    (void)snprintf(drv, sizeof(drv), "driver off");
  }
  g_rot_pos_steps = stepgen_position(ROT_DRIVER_ID);
  console_printf(
      "  R %-14s ang  %8.3f deg (%+ld ustep)  MSCNT %4u  %s  mv %lu\r\n",
      (g_rot_state != ROT_ST_IDLE) ? "MOVING"
                                   : (g_rot_enabled ? "HOLD" : "IDLE"),
      (double)((float)g_rot_pos_steps * ROT_DEG_PER_USTEP),
      (long)g_rot_pos_steps, (unsigned)g_rot_last_mscnt, drv,
      (unsigned long)g_rot_moves);
}

static void print_status(void) {
  uint8_t ax;
  const uint32_t t = HAL_GetTick();

  console_printf("[%5lu.%03lu] %s, mode %s\r\n", (unsigned long)(t / 1000U),
                 (unsigned long)(t % 1000U), k_sys_names[g_sys],
                 (g_mode == AX_CYCLE_BOUNCE) ? "bounce" : "soft");
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    print_axis_status(ax);
  }
  print_rot_status();
}

/* ------------------------------------------------------------------------ */
/* Rotation (Theta / MOTOR2_1) Motion & Angle Precision Runner              */
/* ------------------------------------------------------------------------ */

static void rot_driver_enable(bool enable) {
  HAL_GPIO_WritePin(TMC_ENN2_GPIO_Port, TMC_ENN2_Pin,
                    enable ? GPIO_PIN_RESET : GPIO_PIN_SET);
  g_rot_enabled = enable;
}

static void dwt_ensure_started(void) {
  if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  }
  DWT->LAR = 0xC5ACCE55U; /* Unlock Cortex-M7 DWT for standalone run */
  if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  }
}

static int32_t round_float_to_i32(float x) {
  return (x >= 0.0f) ? (int32_t)(x + 0.5f) : (int32_t)(x - 0.5f);
}

static void rot_build_cfg(axis_cfg_t *out) {
  *out = *axis_ctrl_cfg(APP_AXIS_X);
  out->name = 'R';
  out->steps_per_mm = ROT_USTEPS_PER_DEG;
  out->tmc.run_current_ma = ROT_RUN_CURRENT_MA;
  out->tmc.home_current_ma = 600U;
  out->tmc.hold_current_pct = 50U;
  /* Switch seamlessly from silent StealthChop2 (< 120 deg/s) into full-torque
   * SpreadCycle (>= 120 deg/s) so rapid slews never suffer StealthChop2
   * back-EMF current collapse. */
  out->tmc.stealth_max_mm_s = ROT_STEALTH_MAX_DEG_S;
}

static void rot_abort(void) {
  stepgen_halt(ROT_DRIVER_ID);
  g_rot_pos_steps = stepgen_position(ROT_DRIVER_ID);
  g_rot_state = ROT_ST_IDLE;
}

static void rot_stop(void) {
  if (g_rot_state == ROT_ST_MOVING) {
    stepgen_stop(ROT_DRIVER_ID);
  } else {
    rot_abort();
  }
}

static void rot_finish_move(uint32_t now) {
  const tmc_axis_info_t *ti = tmc_axis_info(ROT_DRIVER_ID);
  uint16_t mscnt_end = 0U;
  uint16_t sg4_end = 0U;
  bool stall_flag = false;
  uint32_t dt_ms;
  int32_t d_mscnt_obs;
  int32_t d_mscnt_exp;
  int32_t phase_err_mscnt;
  float phase_err_deg;

  g_rot_pos_steps = stepgen_position(ROT_DRIVER_ID);
  dt_ms = now - g_rot_t0_ms;

  (void)tmc_axis_read_mscnt(ROT_DRIVER_ID, &mscnt_end);
  (void)tmc_axis_read_sg(ROT_DRIVER_ID, &sg4_end, &stall_flag);
  (void)tmc_axis_poll_health(ROT_DRIVER_ID);
  (void)tmc_axis_poll_adc(ROT_DRIVER_ID);
  g_rot_last_mscnt = mscnt_end;

  d_mscnt_obs = (int32_t)((mscnt_end - g_rot_mscnt_start) & 0x3FFU);
  {
    const bool inv = axis_ctrl_cfg(APP_AXIS_X)->tmc.invert_dir;
    const int32_t sign = inv ? 1 : -1;
    d_mscnt_exp =
        (int32_t)(((uint32_t)(sign * g_rot_delta_steps * 16)) & 0x3FFU);
  }
  phase_err_mscnt = (int32_t)((d_mscnt_obs - d_mscnt_exp) & 0x3FFU);
  if (phase_err_mscnt > 512) {
    phase_err_mscnt -= 1024;
  }
  phase_err_deg = ((float)phase_err_mscnt / 16.0f) * ROT_DEG_PER_USTEP;

  LOG("[ROT] cmd %+.3f deg -> actual %+.3f deg (quant %+.4f deg) | usteps %+ld "
      "(pos %+ld) | MSCNT %u->%u (obs %ld, exp %ld, err %+ld = %+.4f deg) | "
      "SG4 %u CS %u %lu ms",
      (double)g_rot_target_deg, (double)g_rot_actual_target_deg,
      (double)g_rot_quant_err_deg, (long)g_rot_delta_steps,
      (long)g_rot_pos_steps, (unsigned)g_rot_mscnt_start, (unsigned)mscnt_end,
      (long)d_mscnt_obs, (long)d_mscnt_exp, (long)phase_err_mscnt,
      (double)phase_err_deg, (unsigned)sg4_end,
      (unsigned)((ti != NULL) ? ti->cs_actual : 0U), (unsigned long)dt_ms);
  g_rot_state = ROT_ST_IDLE;
}

static void rot_start_stepgen(uint32_t now) {
  (void)tmc_axis_poll_health(ROT_DRIVER_ID);
  if (tmc_axis_read_mscnt(ROT_DRIVER_ID, &g_rot_mscnt_start) != AXIS_HW_OK) {
    LOG("[ROT] failed to read initial MSCNT on MOTOR2_1");
    g_rot_state = ROT_ST_IDLE;
    return;
  }
  g_rot_last_mscnt = g_rot_mscnt_start;
  g_rot_t0_ms = now;
  if (g_rot_delta_steps != 0) {
    stepgen_move_to(ROT_DRIVER_ID, g_rot_target_steps, g_rot_vmax, g_rot_accel);
    g_rot_state = ROT_ST_MOVING;
  } else {
    rot_finish_move(now);
  }
}

static void rot_step(uint32_t now) {
  switch (g_rot_state) {
  case ROT_ST_IDLE:
    return;
  case ROT_ST_ENERGIZE:
    if ((now - g_rot_t_state) >= 20U) {
      rot_start_stepgen(now);
    }
    return;
  case ROT_ST_MOVING:
    g_rot_pos_steps = stepgen_position(ROT_DRIVER_ID);
    if (!stepgen_busy(ROT_DRIVER_ID)) {
      g_rot_moves++;
      g_rot_t_state = now;
      /* Non-blocking 20 ms MicroPlyer settle (1/16 -> 1/256 interpolator)
       * before latching terminal 10-bit MSCNT. */
      g_rot_state = ROT_ST_SETTLE;
    }
    return;
  case ROT_ST_SETTLE:
    if ((now - g_rot_t_state) >= 20U) {
      rot_finish_move(now);
    }
    return;
  }
}

static bool rot_move_to_deg(float target_deg, float speed_deg_s,
                            float accel_deg_s2) {
  const tmc_axis_info_t *ti = tmc_axis_info(ROT_DRIVER_ID);
  const uint32_t now = HAL_GetTick();
  const int32_t target_steps =
      round_float_to_i32(target_deg * ROT_USTEPS_PER_DEG);

  if ((ti == NULL) || !ti->configured) {
    LOG("[ROT] MOTOR2_1 driver not configured");
    return false;
  }
  if (g_rot_state != ROT_ST_IDLE) {
    LOG("[ROT] busy");
    return false;
  }

  g_rot_pos_steps = stepgen_position(ROT_DRIVER_ID);
  g_rot_target_deg = target_deg;
  g_rot_target_steps = target_steps;
  g_rot_delta_steps = target_steps - g_rot_pos_steps;
  g_rot_actual_target_deg = (float)target_steps * ROT_DEG_PER_USTEP;
  g_rot_quant_err_deg = g_rot_actual_target_deg - target_deg;
  g_rot_vmax = ((speed_deg_s > 1.0f) ? speed_deg_s : ROT_DEFAULT_DEG_S) *
               ROT_USTEPS_PER_DEG;
  g_rot_accel =
      ((accel_deg_s2 > 10.0f) ? accel_deg_s2 : ROT_DEFAULT_ACCEL_DEG) *
      ROT_USTEPS_PER_DEG;

  if (!g_rot_enabled) {
    rot_driver_enable(true);
    g_rot_t_state = now;
    g_rot_state = ROT_ST_ENERGIZE;
    return true;
  }
  rot_start_stepgen(now);
  return true;
}

/* ------------------------------------------------------------------------ */
/* Actions                                                                  */
/* ------------------------------------------------------------------------ */

static void start_cycles(void) {
  uint8_t ax;
  bool any = false;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    any = any || axis_ctrl_status(ax)->homed;
  }
  /* The sequencer starts every homed axis as soon as it is READY (an axis
   * may still be decelerating from a previous stop). */
  if (!any) {
    LOG("[SYS] no homed axis ready (driver still initialising?)");
  }
  set_sys(any ? SYS_RUNNING : SYS_IDLE);
}

static void action_start(void) {
  uint8_t ax;
  bool need_home = false;

  if (g_sys == SYS_FAULT) {
    LOG("[SYS] fault active - send 'clear' or press B1 first");
    return;
  }
  if (g_sys == SYS_WAIT_DRIVERS) {
    LOG("[SYS] no TMC2240 ready yet");
    return;
  }
  if ((g_sys == SYS_RUNNING) || (g_sys == SYS_HOMING)) {
    return;
  }
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const axis_status_t *st = axis_ctrl_status(ax);
    if (axis_present(ax) && !st->homed) {
      g_home_pending[ax] = true;
      need_home = true;
    }
  }
  g_home_single = false;
  g_cycle_after_home = true;
  if (need_home) {
    set_sys(SYS_HOMING);
  } else {
    start_cycles();
  }
}

static void action_stop(void) {
  uint8_t ax;
  bool homed = false;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    g_home_pending[ax] = false;
    axis_ctrl_stop(ax);
    homed = homed || axis_ctrl_status(ax)->homed;
  }
  rot_stop();
  if ((g_sys != SYS_FAULT) && (g_sys != SYS_WAIT_DRIVERS)) {
    set_sys(homed ? SYS_PAUSED : SYS_IDLE);
  }
}

static void action_home(int only_ax, bool single_end) {
  uint8_t ax;
  bool any = false;

  if ((g_sys == SYS_FAULT) || (g_sys == SYS_WAIT_DRIVERS)) {
    LOG("[SYS] cannot home in state %s", k_sys_names[g_sys]);
    return;
  }
  if ((g_sys == SYS_RUNNING) || (g_sys == SYS_HOMING)) {
    LOG("[SYS] stop first");
    return;
  }
  if ((only_ax >= 0) && !axis_present((uint8_t)only_ax)) {
    LOG("[SYS] %c driver not ready yet", axis_name((uint8_t)only_ax));
    return;
  }
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    g_home_pending[ax] =
        axis_present(ax) && ((only_ax < 0) || ((int)ax == only_ax));
    any = any || g_home_pending[ax];
  }
  if (!any) {
    LOG("[SYS] no driver ready to home");
    return;
  }
  g_home_single = single_end;
  g_cycle_after_home = false;
  set_sys(SYS_HOMING);
}

static void action_off(void) {
  uint8_t ax;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    g_home_pending[ax] = false;
    axis_ctrl_disable(ax);
  }
  rot_abort();
  rot_driver_enable(false);
  LOG("[SYS] drivers disabled (ENN high) - axes must be re-homed");
  if ((g_sys != SYS_FAULT) && (g_sys != SYS_WAIT_DRIVERS)) {
    set_sys(SYS_IDLE);
  }
}

static void action_clear(void) {
  uint8_t ax;
  bool any = false;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    g_home_pending[ax] = false;
    any = axis_ctrl_clear_fault(ax) || any;
  }
  if (g_sys == SYS_FAULT) {
    LOG("[SYS] faults cleared%s",
        any ? " - drivers are re-initialised automatically" : "");
    set_sys(SYS_IDLE);
  }
}

/* ------------------------------------------------------------------------ */
/* Commands                                                                 */
/* ------------------------------------------------------------------------ */

typedef struct {
  const char *name;
  const char *args;
  const char *help;
  void (*fn)(int argc, char *argv[]);
} cmd_t;

static void cmd_help(int argc, char *argv[]);

static void cmd_status(int argc, char *argv[]) {
  (void)argc;
  (void)argv;
  print_status();
}

static void cmd_start(int argc, char *argv[]) {
  (void)argc;
  (void)argv;
  action_start();
}

static void cmd_stop(int argc, char *argv[]) {
  (void)argc;
  (void)argv;
  action_stop();
}

static void cmd_home_common(int argc, char *argv[], bool single_end) {
  int ax = -1;

  if (argc >= 2) {
    ax = parse_axis(argv[1]);
    if (ax < 0) {
      console_printf("usage: %s [z|x]\r\n", argv[0]);
      return;
    }
  }
  action_home(ax, single_end);
}

static void cmd_home(int argc, char *argv[]) {
  cmd_home_common(argc, argv, false);
}

static void cmd_home1(int argc, char *argv[]) {
  cmd_home_common(argc, argv, true);
}

static void cmd_off(int argc, char *argv[]) {
  (void)argc;
  (void)argv;
  action_off();
}

static void cmd_clear(int argc, char *argv[]) {
  (void)argc;
  (void)argv;
  action_clear();
}

static void cmd_mode(int argc, char *argv[]) {
  if ((argc >= 2) && (strcmp(argv[1], "soft") == 0)) {
    g_mode = AX_CYCLE_SOFT;
  } else if ((argc >= 2) && (strcmp(argv[1], "bounce") == 0)) {
    g_mode = AX_CYCLE_BOUNCE;
  } else {
    console_printf("usage: mode soft|bounce\r\n");
    return;
  }
  console_printf("cycle mode: %s (applies at the next start)\r\n",
                 (g_mode == AX_CYCLE_SOFT)
                     ? "soft limits, step counting"
                     : "bounce, StallGuard4 at every end");
}

/* Parse "<cmd> <axis> <number>" with range check. */
static bool axis_value(int argc, char *argv[], float lo, float hi, int *ax,
                       float *value) {
  if ((argc < 3) || ((*ax = parse_axis(argv[1])) < 0) ||
      !cmd_parse_float(argv[2], value) || (*value < lo) || (*value > hi)) {
    console_printf("usage: %s <axis> <%g..%g>\r\n", argv[0], (double)lo,
                   (double)hi);
    return false;
  }
  return true;
}

static void cmd_move(int argc, char *argv[]) {
  int ax;
  float mm;

  if (!axis_value(argc, argv, -10000.0f, 10000.0f, &ax, &mm)) {
    return;
  }
  if ((g_sys == SYS_RUNNING) || (g_sys == SYS_HOMING)) {
    console_printf("stop the cycle first\r\n");
    return;
  }
  if (!axis_ctrl_move_mm((uint8_t)ax, mm)) {
    console_printf("%c: not homed or busy\r\n", axis_name((uint8_t)ax));
    return;
  }
  set_sys(SYS_PAUSED);
}

static void cmd_jog(int argc, char *argv[]) {
  int ax;
  float delta_mm;

  if (!axis_value(argc, argv, -500.0f, 500.0f, &ax, &delta_mm)) {
    return;
  }
  if ((g_sys == SYS_FAULT) || (g_sys == SYS_WAIT_DRIVERS)) {
    console_printf("cannot jog in state %s\r\n", k_sys_names[g_sys]);
    return;
  }
  if ((g_sys == SYS_RUNNING) || (g_sys == SYS_HOMING)) {
    console_printf("stop homing/cycling first\r\n");
    return;
  }
  if (!axis_ctrl_jog_mm((uint8_t)ax, delta_mm)) {
    console_printf("%c: driver not ready or busy\r\n", axis_name((uint8_t)ax));
    return;
  }
  LOG("[JOG] %c: relative %+.2f mm", axis_name((uint8_t)ax), (double)delta_mm);
}

static void cmd_rot(int argc, char *argv[]) {
  float deg = 0.0f;
  float speed = ROT_DEFAULT_DEG_S;
  float accel = ROT_DEFAULT_ACCEL_DEG;

  if (argc < 2) {
    console_printf("usage: rot <deg|zero|off> [speed_deg_s] [accel_deg_s2]\r\n");
    return;
  }
  if (strcmp(argv[1], "zero") == 0) {
    rot_abort();
    (void)stepgen_set_position(ROT_DRIVER_ID, 0);
    g_rot_pos_steps = 0;
    (void)tmc_axis_read_mscnt(ROT_DRIVER_ID, &g_rot_last_mscnt);
    LOG("[ROT] origin zeroed at MSCNT %u", (unsigned)g_rot_last_mscnt);
    return;
  }
  if (strcmp(argv[1], "off") == 0) {
    rot_abort();
    rot_driver_enable(false);
    LOG("[ROT] MOTOR2_1 disabled (ENN2 high)");
    return;
  }
  if (!cmd_parse_float(argv[1], &deg) || (deg < -36000.0f) ||
      (deg > 36000.0f)) {
    console_printf("usage: rot <-36000..36000> [speed_deg_s] [accel_deg_s2]\r\n");
    return;
  }
  if (argc >= 3) {
    if (!cmd_parse_float(argv[2], &speed) || (speed < 5.0f) ||
        (speed > 3600.0f)) {
      console_printf("rot speed must be 5..3600 deg/s\r\n");
      return;
    }
  }
  if (argc >= 4) {
    if (!cmd_parse_float(argv[3], &accel) || (accel < 50.0f) ||
        (accel > 20000.0f)) {
      console_printf("rot accel must be 50..20000 deg/s2\r\n");
      return;
    }
  }
  (void)rot_move_to_deg(deg, speed, accel);
}

/* Tunable parameters for "set <axis> <param> <value>" / "get [axis]". */
typedef enum {
  P_SPEED = 0,
  P_ACCEL,
  P_MARGIN,
  P_DWELL,
  P_HSPEED,
  P_HACCEL,
  P_RETRACT,
  P_SG,
  P_SGRATIO,
  P_SGMIN,
  P_BLANK,
  P_CONFIRM,
  P_CURRENT,
  P_HCURRENT,
  P_COUNT
} param_id_t;

typedef struct {
  const char *name;
  float min;
  float max;
  const char *unit;
  const char *help;
} param_t;

static const param_t k_params[P_COUNT] = {
    [P_SPEED] = {"speed", 0.5f, 1000.0f, "mm/s", "cycle/move speed"},
    [P_ACCEL] = {"accel", 10.0f, 50000.0f, "mm/s2", "cycle/move acceleration"},
    [P_MARGIN] = {"margin", 0.0f, 100.0f, "mm",
                  "soft limit distance from the stops (next homing)"},
    [P_DWELL] = {"dwell", 0.0f, 10000.0f, "ms", "pause at each end"},
    [P_HSPEED] = {"hspeed", 0.5f, 500.0f, "mm/s", "StallGuard4 seek speed"},
    [P_HACCEL] = {"haccel", 10.0f, 50000.0f, "mm/s2", "seek acceleration"},
    [P_RETRACT] = {"retract", 0.5f, 50.0f, "mm", "back-off after a stall"},
    [P_SG] = {"sg", 0.0f, 255.0f, "", "static SG4_THRS (stall at SG4 <= 2x)"},
    [P_SGRATIO] = {"sgratio", 0.1f, 0.9f, "",
                   "stall below this fraction of free-run SG4"},
    [P_SGMIN] = {"sgmin", 0.0f, 500.0f, "", "lowest trusted free-run SG4"},
    [P_BLANK] = {"blank", 0.0f, 2000.0f, "ms",
                 "SG4 ignored after reaching seek speed"},
    [P_CONFIRM] = {"confirm", 1.0f, 50.0f, "",
                   "consecutive SG4 samples to confirm a stall"},
    [P_CURRENT] = {"current", 100.0f, 2000.0f, "mA",
                   "RMS run current (re-initialises driver)"},
    [P_HCURRENT] = {"hcurrent", 50.0f, 2000.0f, "mA",
                    "RMS homing current (re-initialises driver)"},
};

static float param_get(const axis_cfg_t *c, param_id_t p) {
  switch (p) {
  case P_SPEED:
    return c->cycle_speed_mm_s;
  case P_ACCEL:
    return c->cycle_accel_mm_s2;
  case P_MARGIN:
    return c->cycle_margin_mm;
  case P_DWELL:
    return (float)c->cycle_dwell_ms;
  case P_HSPEED:
    return c->home_speed_mm_s;
  case P_HACCEL:
    return c->home_accel_mm_s2;
  case P_RETRACT:
    return c->home_retract_mm;
  case P_SG:
    return (float)c->tmc.sg4_thrs_home;
  case P_SGRATIO:
    return c->stall.drop_ratio;
  case P_SGMIN:
    return (float)c->stall.min_baseline;
  case P_BLANK:
    return (float)c->stall.blank_ms;
  case P_CONFIRM:
    return (float)c->stall.confirm;
  case P_CURRENT:
    return (float)c->tmc.run_current_ma;
  case P_HCURRENT:
    return (float)c->tmc.home_current_ma;
  default:
    return 0.0f;
  }
}

static void reinit_driver(uint8_t ax) {
  axis_ctrl_disable(ax);
  tmc_axis_mark_unconfigured(ax);
  axis_ctrl_set_driver_ready(ax, false); /* probe_drivers() re-configures it */
}

static bool param_set(uint8_t ax, param_id_t p, float v) {
  axis_cfg_t *c = axis_ctrl_cfg(ax);

  if (((p == P_CURRENT) || (p == P_HCURRENT)) && axis_ctrl_is_busy(ax)) {
    console_printf("stop the axis first\r\n");
    return false;
  }
  switch (p) {
  case P_SPEED:
    c->cycle_speed_mm_s = v;
    break;
  case P_ACCEL:
    c->cycle_accel_mm_s2 = v;
    break;
  case P_MARGIN:
    c->cycle_margin_mm = v;
    break;
  case P_DWELL:
    c->cycle_dwell_ms = (uint16_t)v;
    break;
  case P_HSPEED:
    c->home_speed_mm_s = v;
    axis_ctrl_config_changed(ax);
    break; /* TCOOLTHRS */
  case P_HACCEL:
    c->home_accel_mm_s2 = v;
    break;
  case P_RETRACT:
    c->home_retract_mm = v;
    break;
  case P_SG:
    c->tmc.sg4_thrs_home = (uint8_t)v;
    c->stall.abs_threshold = (uint16_t)(2U * (uint16_t)c->tmc.sg4_thrs_home);
    axis_ctrl_config_changed(ax);
    break;
  case P_SGRATIO:
    c->stall.drop_ratio = v;
    break;
  case P_SGMIN:
    c->stall.min_baseline = (uint16_t)v;
    break;
  case P_BLANK:
    c->stall.blank_ms = (uint16_t)v;
    break;
  case P_CONFIRM:
    c->stall.confirm = (uint8_t)v;
    break;
  case P_CURRENT:
    c->tmc.run_current_ma = (uint16_t)v;
    if (c->tmc.home_current_ma > c->tmc.run_current_ma) {
      c->tmc.home_current_ma = c->tmc.run_current_ma;
    }
    reinit_driver(ax);
    break;
  case P_HCURRENT:
    c->tmc.home_current_ma = (uint16_t)((v > (float)c->tmc.run_current_ma)
                                            ? (float)c->tmc.run_current_ma
                                            : v);
    reinit_driver(ax);
    break;
  default:
    return false;
  }
  return true;
}

static void print_params(uint8_t ax) {
  const axis_cfg_t *c = axis_ctrl_cfg(ax);
  unsigned i;

  console_printf("  %c:", c->name);
  for (i = 0U; i < (unsigned)P_COUNT; i++) {
    console_printf(" %s=%g", k_params[i].name,
                   (double)param_get(c, (param_id_t)i));
  }
  console_printf("\r\n");
}

static void cmd_get(int argc, char *argv[]) {
  uint8_t ax;
  const int only = (argc >= 2) ? parse_axis(argv[1]) : -1;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    if ((only < 0) || ((int)ax == only)) {
      print_params(ax);
    }
  }
}

static void cmd_set(int argc, char *argv[]) {
  int ax;
  unsigned i;
  float v;

  if ((argc < 4) || ((ax = parse_axis(argv[1])) < 0)) {
    console_printf("usage: set <axis> <param> <value>; params:\r\n");
    for (i = 0U; i < (unsigned)P_COUNT; i++) {
      console_printf("  %-8s %g..%g %-5s %s\r\n", k_params[i].name,
                     (double)k_params[i].min, (double)k_params[i].max,
                     k_params[i].unit, k_params[i].help);
    }
    return;
  }
  for (i = 0U; i < (unsigned)P_COUNT; i++) {
    if (strcmp(argv[2], k_params[i].name) == 0) {
      break;
    }
  }
  if (i == (unsigned)P_COUNT) {
    console_printf("unknown parameter '%s' (type 'set' for the list)\r\n",
                   argv[2]);
    return;
  }
  if (!cmd_parse_float(argv[3], &v) || (v < k_params[i].min) ||
      (v > k_params[i].max)) {
    console_printf("%s: value must be %g..%g %s\r\n", k_params[i].name,
                   (double)k_params[i].min, (double)k_params[i].max,
                   k_params[i].unit);
    return;
  }
  if (param_set((uint8_t)ax, (param_id_t)i, v)) {
    console_printf("%c: %s = %g %s\r\n", axis_name((uint8_t)ax),
                   k_params[i].name,
                   (double)param_get(axis_ctrl_cfg((uint8_t)ax), (param_id_t)i),
                   k_params[i].unit);
  }
}
static void print_encoder(uint8_t ax) {
  const encoder_info_t *ei = encoder_info(ax);

  if (ei == NULL) {
    return;
  }
  console_printf(
      "  AS5600 %c: %s, last %s, raw %u (uncal %u), counts %ld, vel %.2f deg/s, STATUS 0x%02X (%s%s%s), "
      "AGC %u, magnitude %u, lut %s (crc 0x%08lX), errors %lu, recoveries %lu, epoch %lu\r\n",
      axis_name(ax), ei->healthy ? "healthy" : "NOT healthy",
      encoder_result_name(ei->last_result), (unsigned)ei->raw,
      (unsigned)ei->raw_uncal, (long)ei->counts, (double)ei->vel_dps,
      (unsigned)ei->status,
      (ei->status & AS5600_STATUS_MAGNET_FOUND) ? "magnet" : "NO magnet",
      (ei->status & AS5600_STATUS_MAGNET_LOW) ? ", weak" : "",
      (ei->status & AS5600_STATUS_MAGNET_HIGH) ? ", strong" : "",
      (unsigned)ei->agc, (unsigned)ei->magnitude,
      encoder_lut_source_name(ei->lut_source), (unsigned long)ei->lut_crc32,
      (unsigned long)ei->errors, (unsigned long)ei->recoveries,
      (unsigned long)ei->epoch);
}

static void cmd_diag(int argc, char *argv[]) {
  uint8_t ax;
  const bool only_m2 =
      (argc >= 2) &&
      ((strcmp(argv[1], "2") == 0) || (strcmp(argv[1], "r") == 0) ||
       (strcmp(argv[1], "R") == 0) || (strcmp(argv[1], "m2") == 0) ||
       (strcmp(argv[1], "M2") == 0));
  const int only = only_m2 ? -2 : ((argc >= 2) ? parse_axis(argv[1]) : -1);

  for (ax = 0U; !only_m2 && (ax < APP_AXIS_COUNT); ax++) {
    const axis_status_t *st = axis_ctrl_status(ax);
    if ((only >= 0) && ((int)ax != only)) {
      continue;
    }
    console_printf("--- axis %c: %s, fault '%s', homed %d, travel %.2f mm, "
                   "soft %.2f..%.2f mm\r\n",
                   axis_name(ax), axis_ctrl_state_name(st->state),
                   axis_ctrl_fault_name(st->fault), (int)st->homed,
                   (double)axis_ctrl_steps_to_mm(ax, st->travel_steps),
                   (double)axis_ctrl_steps_to_mm(ax, st->soft_min),
                   (double)axis_ctrl_steps_to_mm(ax, st->soft_max));
    console_printf(
        "    StallGuard4: SG4 %u, baseline %.0f, SG4_THRS %u, last stall %s; "
        "encoder ratio %.4f (%s), peak err %.3f mm, trims %lu (%+ld ustep); "
        "bounce dev %.3f/max %.3f mm\r\n",
        (unsigned)st->sg, (double)st->sg_baseline, (unsigned)st->sg_thr,
        stall_source_name(st->last_stall), (double)st->enc_ratio,
        st->enc_ok ? "calibrated" : "not used",
        (double)axis_ctrl_steps_to_mm(ax, st->follow_err_peak),
        (unsigned long)st->trim_count, (long)st->last_trim_steps,
        (double)axis_ctrl_steps_to_mm(ax, st->last_dev_steps),
        (double)axis_ctrl_steps_to_mm(ax, st->max_dev_steps));
    tmc_axis_dump(ax, console_printf);
    print_encoder(ax);
  }
  if ((only < 0) || only_m2) {
    console_printf("--- slot MOTOR2_1 (Rotation Theta, TMC2240 #2, CS=PC6, "
                   "STEP=PF11, DIR=PG3, ENN=PG5): pos %.3f deg (%+ld ustep), "
                   "moves %lu\r\n",
                   (double)((float)g_rot_pos_steps * ROT_DEG_PER_USTEP),
                   (long)g_rot_pos_steps, (unsigned long)g_rot_moves);
    tmc_axis_dump(2U, console_printf);
  }
  console_printf("  console dropped %lu bytes, usb %s, step timer %lu Hz\r\n",
                 (unsigned long)console_dropped_bytes(),
                 console_usb_connected()
                     ? "connected"
                     : (console_usb_mounted() ? "mounted" : "unplugged"),
                 (unsigned long)stepgen_timer_hz(0U));
}

static void cmd_log(int argc, char *argv[]) {
  uint32_t level;

  if ((argc < 2) || !cmd_parse_u32(argv[1], &level) || (level > 2U)) {
    console_printf("usage: log 0|1|2  (events | +status | +SG4 trace)\r\n");
    return;
  }
  g_log_level = (uint8_t)level;
}

#define CAL_LUT_STOPS 50U
#define CAL_LUT_SAMPLES_PER_STOP 16U
#define CAL_LUT_SETTLE_MS 100U
#define CAL_LUT_MOVE_TIMEOUT_MS 5000U

static bool cal_lut_wait_stop(uint8_t ax, uint32_t timeout_ms) {
  const uint32_t t0 = HAL_GetTick();
  while (stepgen_busy(ax)) {
    console_poll();
    if ((uint32_t)(HAL_GetTick() - t0) > timeout_ms) {
      stepgen_halt(ax);
      return false;
    }
  }
  return true;
}

static bool cal_flash_guard_idle(const char *cmd) {
  if ((g_sys == SYS_FAULT) || (g_sys == SYS_WAIT_DRIVERS) ||
      (g_sys == SYS_RUNNING) || (g_sys == SYS_HOMING)) {
    console_printf("%s requires idle state (current: %s)\r\n",
                   cmd, k_sys_names[g_sys]);
    return false;
  }
  if (stepgen_busy(APP_AXIS_Z) || stepgen_busy(APP_AXIS_X)) {
    console_printf("%s refused: an axis is currently moving (Flash erase stalls step ISRs)\r\n",
                   cmd);
    return false;
  }
  return true;
}

static bool cal_lut_sample_circular_mean(uint8_t ax, uint16_t *out_mean) {
  uint16_t samples[CAL_LUT_SAMPLES_PER_STOP];
  uint32_t k;

  for (k = 0U; k < CAL_LUT_SAMPLES_PER_STOP; k++) {
    if (!encoder_read_raw_uncal(ax, &samples[k])) {
      return false;
    }
    HAL_Delay(2U);
  }
  *out_mean = as5600_lut_circular_mean_u12(samples, CAL_LUT_SAMPLES_PER_STOP);
  return true;
}

static void cmd_cal_lut(int argc, char *argv[]) {
  int ax_i;
  uint8_t ax;
  uint32_t harmonics = AS5600_LUT_DEFAULT_HARMONICS;
  const axis_cfg_t *cfg;
  const encoder_info_t *ei;
  int32_t p0;
  int32_t steps_per_stop;
  float vmax_steps;
  float accel_steps;
  float ref_deg[CAL_LUT_STOPS];
  uint16_t cw_raw[CAL_LUT_STOPS];
  uint16_t ccw_raw[CAL_LUT_STOPS];
  as5600_lut_t lut;
  as5600_lut_metrics_t metrics;
  as5600_result_t r;
  uint32_t i;

  if (argc < 2) {
    console_printf("usage: cal_lut <x|z> [harmonics 1..%u]\r\n",
                   (unsigned)AS5600_LUT_MAX_HARMONICS);
    return;
  }
  ax_i = parse_axis(argv[1]);
  if (ax_i < 0) {
    console_printf("unknown axis '%s' (use x or z)\r\n", argv[1]);
    return;
  }
  ax = (uint8_t)ax_i;
  if (argc >= 3) {
    if (!cmd_parse_u32(argv[2], &harmonics) || (harmonics < 1U) ||
        (harmonics > AS5600_LUT_MAX_HARMONICS)) {
      console_printf("harmonics must be 1..%u\r\n",
                     (unsigned)AS5600_LUT_MAX_HARMONICS);
      return;
    }
  }
  if (!cal_flash_guard_idle("cal_lut")) {
    return;
  }
  ei = encoder_info(ax);
  if ((ei == NULL) || !ei->healthy) {
    console_printf("%c: encoder not healthy\r\n", axis_name(ax));
    return;
  }
  if ((ei->status & (AS5600_STATUS_MAGNET_LOW | AS5600_STATUS_MAGNET_HIGH)) != 0U) {
    console_printf("[CAL_LUT] WARN %c: magnet status 0x%02X (AGC=%u) out of optimal band\r\n",
                   axis_name(ax), (unsigned)ei->status, (unsigned)ei->agc);
  }
  if (!axis_present(ax)) {
    console_printf("[CAL_LUT] %c: ERR reason=driver_not_ready\r\n",
                   axis_name(ax));
    return;
  }
  cfg = axis_ctrl_cfg(ax);
  steps_per_stop = (int32_t)(4U * (uint32_t)cfg->tmc.microsteps); /* 4 fullsteps = 7.2 deg */
  vmax_steps = 50.0f * (float)cfg->tmc.microsteps;               /* 0.25 rev/s */
  accel_steps = 400.0f * (float)cfg->tmc.microsteps;             /* 2.0 rev/s^2 */
  p0 = stepgen_position(ax);

  {
    const axis_status_t *st = axis_ctrl_status(ax);
    const bool was_homed = st->homed;
    const int32_t rev_steps = steps_per_stop * (int32_t)CAL_LUT_STOPS;
    bool sweep_ok = true;

    if (was_homed && ((p0 + rev_steps) > st->soft_max)) {
      console_printf("[CAL_LUT] %c: ERR reason=insufficient_headroom\r\n",
                     axis_name(ax));
      return;
    }
    if (!was_homed) {
      axis_hw_set_limits(ax, INT32_MIN, INT32_MAX);
      (void)axis_hw_take_limit_hit(ax);
    }
    if (axis_hw_apply_profile(ax, AXIS_PROFILE_RUN, cfg) != AXIS_HW_OK) {
      console_printf("[CAL_LUT] %c: ERR reason=driver_profile\r\n",
                     axis_name(ax));
      return;
    }
    axis_hw_driver_enable(ax, true);
    HAL_Delay(50U);

    console_printf("[CAL_LUT] %c: starting 50-stop CW+CCW sweep (1 rev = %ld usteps, H=%u)...\r\n",
                   axis_name(ax), (long)rev_steps, (unsigned)harmonics);

    /* CW sweep: stops 0 .. 49 (7.2 deg / 1 electrical cycle per stop) */
    for (i = 0U; sweep_ok && (i < CAL_LUT_STOPS); i++) {
      ref_deg[i] = (float)i * (360.0f / (float)CAL_LUT_STOPS);
      stepgen_move_to(ax, p0 + ((int32_t)i * steps_per_stop), vmax_steps, accel_steps);
      if (!cal_lut_wait_stop(ax, CAL_LUT_MOVE_TIMEOUT_MS)) {
        console_printf("[CAL_LUT] %c: ERR reason=cw_timeout stop=%lu\r\n",
                       axis_name(ax), (unsigned long)i);
        sweep_ok = false;
        break;
      }
      HAL_Delay(CAL_LUT_SETTLE_MS);
      if (!cal_lut_sample_circular_mean(ax, &cw_raw[i])) {
        console_printf("[CAL_LUT] %c: ERR reason=cw_enc_read stop=%lu\r\n",
                       axis_name(ax), (unsigned long)i);
        sweep_ok = false;
        break;
      }
    }
    /* Complete full 360 deg turn before reversing for symmetric backlash */
    if (sweep_ok) {
      stepgen_move_to(ax, p0 + rev_steps, vmax_steps, accel_steps);
      if (!cal_lut_wait_stop(ax, CAL_LUT_MOVE_TIMEOUT_MS)) {
        console_printf("[CAL_LUT] %c: ERR reason=turnaround_timeout\r\n", axis_name(ax));
        sweep_ok = false;
      } else {
        HAL_Delay(CAL_LUT_SETTLE_MS);
      }
    }

    /* CCW sweep: stops 49 .. 0 */
    for (i = CAL_LUT_STOPS; sweep_ok && (i > 0U); i--) {
      const uint32_t idx = i - 1U;
      stepgen_move_to(ax, p0 + ((int32_t)idx * steps_per_stop), vmax_steps, accel_steps);
      if (!cal_lut_wait_stop(ax, CAL_LUT_MOVE_TIMEOUT_MS)) {
        console_printf("[CAL_LUT] %c: ERR reason=ccw_timeout stop=%lu\r\n",
                       axis_name(ax), (unsigned long)idx);
        sweep_ok = false;
        break;
      }
      HAL_Delay(CAL_LUT_SETTLE_MS);
      if (!cal_lut_sample_circular_mean(ax, &ccw_raw[idx])) {
        console_printf("[CAL_LUT] %c: ERR reason=ccw_enc_read stop=%lu\r\n",
                       axis_name(ax), (unsigned long)idx);
        sweep_ok = false;
        break;
      }
    }

    if (!was_homed) {
      axis_hw_driver_enable(ax, false);
    }
    if (!sweep_ok) {
      return;
    }
  }

  r = as5600_lut_build_cw_ccw(&lut, ref_deg, cw_raw, ccw_raw, CAL_LUT_STOPS,
                              0, (uint8_t)harmonics, &metrics);
  if ((r != AS5600_OK) || !as5600_lut_is_monotone(&lut)) {
    console_printf("[CAL_LUT] %c: ERR reason=build_rejected err=%d monotone=%d\r\n",
                   axis_name(ax), (int)r, (int)as5600_lut_is_monotone(&lut));
    return;
  }

  {
    as5600_result_t save_err = AS5600_OK;
    const bool saved = encoder_lut_set(ax, &lut, true, &save_err);

    console_printf("[CAL_LUT] %c: DONE H=%u sign=%+d in_p2p=%.3f deg (rms %.3f) -> "
                   "out_p2p=%.3f deg (rms %.3f), hyst=%.3f deg, crc=0x%08lX, flash=%s (err=%d)\r\n",
                   axis_name(ax), (unsigned)harmonics, (int)metrics.detected_sign,
                   (double)metrics.inl_before_p2p_deg, (double)metrics.inl_before_rms_deg,
                   (double)metrics.inl_after_p2p_deg, (double)metrics.inl_after_rms_deg,
                   (double)metrics.fwd_rev_hyst_rms_deg,
                   (unsigned long)lut.crc32, saved ? "SAVED" : "FAIL",
                   (int)save_err);
  }
}

static void cmd_lut_status(int argc, char *argv[]) {
  int only = -1;
  uint8_t ax;
  as5600_lut_store_info_t sinfo;

  if (argc >= 2) {
    only = parse_axis(argv[1]);
    if (only < 0) {
      console_printf("usage: lut_status [x|z]\r\n");
      return;
    }
  }
  (void)as5600_lut_store_inspect(as5600_stm32_flash_ops(), &sinfo);
  console_printf("[LUT] sector3 addr=0x%08lX state=%s slot=%lu/%lu axis_mask=0x%02X seq=%lu "
                 "x_saved=%d z_saved=%d\r\n",
                 (unsigned long)AS5600_STM32H7_CAL_FLASH_ADDR,
                 sinfo.record_valid ? "VALID" : "EMPTY",
                 (unsigned long)sinfo.active_slot,
                 (unsigned long)sinfo.total_slots,
                 (unsigned)sinfo.axis_mask, (unsigned long)sinfo.seq,
                 (int)sinfo.axis_valid[AS5600_LUT_STORE_AXIS_X],
                 (int)sinfo.axis_valid[AS5600_LUT_STORE_AXIS_Z]);
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const encoder_info_t *ei = encoder_info(ax);
    if ((only >= 0) && ((int)ax != only)) {
      continue;
    }
    if (ei == NULL) {
      continue;
    }
    console_printf("[LUT] axis=%c store_slot=%u active=%s src=%s crc=0x%08lX monotone=%d vel_dps=%.2f\r\n",
                   axis_name(ax), (unsigned)encoder_store_axis(ax),
                   ei->lut_valid ? "yes" : "no",
                   encoder_lut_source_name(ei->lut_source),
                   (unsigned long)ei->lut_crc32,
                   ei->lut_valid ? (int)as5600_lut_is_monotone(encoder_lut_get(ax)) : 0,
                   (double)ei->vel_dps);
  }
}

static void cmd_lut_clear(int argc, char *argv[]) {
  as5600_result_t err = AS5600_OK;
  int ax_i;

  if (argc < 2) {
    console_printf("usage: lut_clear <x|z|all>\r\n");
    return;
  }
  if (!cal_flash_guard_idle("lut_clear")) {
    return;
  }
  if (strcmp(argv[1], "all") == 0) {
    uint8_t ax;
    err = as5600_lut_store_clear(as5600_stm32_flash_ops());
    for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
      encoder_lut_clear_ram(ax);
    }
    console_printf("[CAL_LUT] all: %s action=clear err=%d\r\n",
                   (err == AS5600_OK) ? "OK" : "ERR", (int)err);
    return;
  }
  ax_i = parse_axis(argv[1]);
  if (ax_i < 0) {
    console_printf("usage: lut_clear <x|z|all>\r\n");
    return;
  }
  if (encoder_lut_clear((uint8_t)ax_i, &err)) {
    console_printf("[CAL_LUT] %c: OK action=clear err=0\r\n",
                   axis_name((uint8_t)ax_i));
  } else {
    console_printf("[CAL_LUT] %c: ERR action=clear err=%d\r\n",
                   axis_name((uint8_t)ax_i), (int)err);
  }
}

static int32_t rtt_scale_centi(float v) {
  const float scaled = v * 100.0f;
  return (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static void rtt_telemetry_emit(void) {
  const encoder_info_t *ex = encoder_info(APP_AXIS_X);
  const encoder_info_t *ez = encoder_info(APP_AXIS_Z);
  const tmc_axis_info_t *tx = tmc_axis_info(APP_AXIS_X);
  const tmc_axis_info_t *tz = tmc_axis_info(APP_AXIS_Z);
  const tmc_axis_info_t *tr = tmc_axis_info(ROT_DRIVER_ID);
  uint16_t sg_tmp = 0U;
  bool stall_tmp = false;
  uint32_t cyc;
  const uint32_t ticks_per_us =
      (SystemCoreClock >= 1000000U) ? (SystemCoreClock / 1000000U) : 400U;
  char line[320];
  int len;
  uint32_t t_ms;
  uint32_t t_frac;
  int32_t xv_c;
  int32_t zv_c;
  uint32_t xv_abs;
  uint32_t zv_abs;
  unsigned xsg = 0U;
  unsigned xcs = 0U;
  unsigned zsg = 0U;
  unsigned zcs = 0U;
  unsigned rsg = 0U;
  unsigned long vm_mv = 0UL;
  int xt_c10 = 0;
  int zt_c10 = 0;

  if (!g_rtt_stream_en || (ex == NULL) || (ez == NULL)) {
    return;
  }

  /* Poll live TMC2240 StallGuard4 on X and Z every RTT frame (~50 us total on SPI1),
   * and R every 4th frame, so SG4 curves stream at full 500-1000 Hz during any motion. */
  if ((tx != NULL) && tx->configured) {
    (void)tmc_axis_read_sg(APP_AXIS_X, &sg_tmp, &stall_tmp);
    xsg = (unsigned)tx->sg4;
    xcs = (unsigned)tx->cs_actual;
    vm_mv = (unsigned long)tx->vm_mv;
    xt_c10 = (int)tx->temp_c10;
  }
  if ((tz != NULL) && tz->configured) {
    (void)tmc_axis_read_sg(APP_AXIS_Z, &sg_tmp, &stall_tmp);
    zsg = (unsigned)tz->sg4;
    zcs = (unsigned)tz->cs_actual;
    if (vm_mv == 0UL) {
      vm_mv = (unsigned long)tz->vm_mv;
    }
    zt_c10 = (int)tz->temp_c10;
  }
  g_rot_pos_steps = stepgen_position(ROT_DRIVER_ID);
  if ((tr != NULL) && tr->configured) {
    if ((g_rot_state != ROT_ST_IDLE) || ((g_rtt_frames_ok & 3U) == 0U)) {
      (void)tmc_axis_read_sg(ROT_DRIVER_ID, &sg_tmp, &stall_tmp);
    }
    rsg = (unsigned)tr->sg4;
  }

  cyc = DWT->CYCCNT;
  g_rtt_elapsed_us += (uint64_t)((uint32_t)(cyc - g_rtt_last_cyc) / ticks_per_us);
  g_rtt_last_cyc = cyc;

  t_ms = (uint32_t)(g_rtt_elapsed_us / 1000ULL);
  t_frac = (uint32_t)((g_rtt_elapsed_us % 1000ULL) / 10ULL);
  xv_c = rtt_scale_centi(ex->vel_dps);
  zv_c = rtt_scale_centi(ez->vel_dps);
  xv_abs = (xv_c < 0) ? (uint32_t)(-xv_c) : (uint32_t)xv_c;
  zv_abs = (zv_c < 0) ? (uint32_t)(-zv_c) : (uint32_t)zv_c;

  len = snprintf(
      line, sizeof(line),
      "t:%lu.%02lu,xr:%u,xu:%u,xc:%ld,xv:%s%lu.%02lu,xp:%ld,xsg:%u,xcs:%u,"
      "xmg:%u,xag:%u,zr:%u,zu:%u,zc:%ld,zv:%s%lu.%02lu,zp:%ld,zsg:%u,zcs:%u,"
      "zmg:%u,zag:%u,rp:%ld,rsg:%u,vm:%lu,xt:%d,zt:%d\n",
      (unsigned long)t_ms, (unsigned long)t_frac, (unsigned)ex->raw,
      (unsigned)ex->raw_uncal, (long)ex->counts, (xv_c < 0) ? "-" : "",
      (unsigned long)(xv_abs / 100U), (unsigned long)(xv_abs % 100U),
      (long)ex->pos_snapshot, xsg, xcs, (unsigned)ex->magnitude,
      (unsigned)ex->agc, (unsigned)ez->raw, (unsigned)ez->raw_uncal,
      (long)ez->counts, (zv_c < 0) ? "-" : "", (unsigned long)(zv_abs / 100U),
      (unsigned long)(zv_abs % 100U), (long)ez->pos_snapshot, zsg, zcs,
      (unsigned)ez->magnitude, (unsigned)ez->agc, (long)g_rot_pos_steps, rsg,
      vm_mv, xt_c10, zt_c10);
  if ((len > 0) && ((size_t)len < sizeof(line))) {
    if (SEGGER_RTT_Write(RTT_CH1_INDEX, line, (unsigned)len) == (unsigned)len) {
      g_rtt_frames_ok++;
    } else {
      g_rtt_frames_drop++;
    }
  }
}

static void cmd_rtt(int argc, char *argv[]) {
  const uint32_t cur_hz = (g_rtt_period_ms > 0U) ? (1000U / g_rtt_period_ms) : 500U;
  if (argc < 2) {
    console_printf("[RTT] ch1=%s rate=%luHz sent=%lu drop=%lu\r\n",
                   g_rtt_stream_en ? "ON" : "OFF", (unsigned long)cur_hz,
                   (unsigned long)g_rtt_frames_ok,
                   (unsigned long)g_rtt_frames_drop);
    return;
  }
  if (strcmp(argv[1], "1") == 0 || strcmp(argv[1], "on") == 0) {
    uint32_t period_ms = APP_ENCODER_PERIOD_MS;
    if (argc >= 3) {
      float hz = 0.0f;
      if (!cmd_parse_float(argv[2], &hz) || (hz < 10.0f) || (hz > 1000.0f)) {
        console_printf("usage: rtt [0|1] [hz: 10..1000]\r\n");
        return;
      }
      period_ms = (uint32_t)((1000.0f / hz) + 0.5f);
      if (period_ms < 1U) {
        period_ms = 1U;
      }
      if (period_ms > 100U) {
        period_ms = 100U;
      }
    }
    g_rtt_period_ms = period_ms;
    g_t_rtt = HAL_GetTick();
    g_rtt_elapsed_us = 0ULL;
    g_rtt_last_cyc = DWT->CYCCNT;
    g_rtt_frames_ok = 0U;
    g_rtt_frames_drop = 0U;
    (void)SEGGER_RTT_ConfigUpBuffer(RTT_CH1_INDEX, "Telemetry", g_rtt_ch1_buf,
                                    sizeof(g_rtt_ch1_buf),
                                    SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    g_rtt_stream_en = true;
    console_printf("[RTT] ch1=ON rate=%luHz buf=%u\r\n",
                   (unsigned long)(1000U / g_rtt_period_ms),
                   (unsigned)sizeof(g_rtt_ch1_buf));
  } else if (strcmp(argv[1], "0") == 0 || strcmp(argv[1], "off") == 0) {
    g_rtt_stream_en = false;
    console_printf("[RTT] ch1=OFF sent=%lu drop=%lu\r\n",
                   (unsigned long)g_rtt_frames_ok,
                   (unsigned long)g_rtt_frames_drop);
  } else {
    console_printf("usage: rtt [0|1] [hz: 10..1000]\r\n");
  }
}

static const cmd_t k_cmds[] = {
    {"help", "", "this list", cmd_help},
    {"status", "", "state of all axes", cmd_status},
    {"start", "", "home (if needed), then cycle all axes", cmd_start},
    {"stop", "", "decelerate and hold position", cmd_stop},
    {"home", "[axis]", "2-end StallGuard4 home (Z then X, or 1 axis)",
     cmd_home},
    {"home1", "[axis]", "1-end StallGuard4 home (Z UP / X MIN, or 1 axis)",
     cmd_home1},
    {"jog", "<axis> <delta>", "relative move in mm (works before homing)",
     cmd_jog},
    {"rot", "<deg|zero|off> [v]", "move rotation motor MOTOR2_1 to angle (deg)",
     cmd_rot},
    {"off", "", "disable the drivers (motors free)", cmd_off},
    {"clear", "", "clear faults (drivers re-initialise)", cmd_clear},
    {"mode", "soft|bounce", "cycle between soft limits / stop to stop",
     cmd_mode},
    {"move", "<axis> <mm>", "move a homed, idle axis", cmd_move},
    {"set", "<axis> <p> <v>", "change a parameter ('set' lists them)", cmd_set},
    {"get", "[axis]", "show the parameters", cmd_get},
    {"diag", "[z|x|2]", "TMC2240 registers, StallGuard, AS5600", cmd_diag},
    {"log", "0|1|2", "telemetry: events / status / SG4 trace", cmd_log},
    {"cal_lut", "<axis> [h]", "50-stop CW+CCW AS5600 LUT calibration + Flash save",
     cmd_cal_lut},
    {"lut_status", "[axis]", "show active AS5600 LUT and Flash Sector 3 status",
     cmd_lut_status},
    {"lut_clear", "<axis|all>", "erase axis AS5600 LUT from Flash and RAM",
     cmd_lut_clear},
    {"rtt", "[0|1] [hz]", "unified RTT Ch 1 telemetry (10..1000 Hz, default 500)",
     cmd_rtt},
};

static void cmd_help(int argc, char *argv[]) {
  size_t i;

  (void)argc;
  (void)argv;
  console_printf("Commands (axis = %c or %c; B1 short press = start/stop, long "
                 "press = off):\r\n",
                 axis_name(0U), axis_name(1U));
  for (i = 0U; i < sizeof(k_cmds) / sizeof(k_cmds[0]); i++) {
    console_printf("  %-8s %-18s %s\r\n", k_cmds[i].name, k_cmds[i].args,
                   k_cmds[i].help);
  }
}

static void execute(char *line) {
  char *argv[CMD_ARGV_MAX];
  const int argc = cmd_tokenize(line, argv, CMD_ARGV_MAX);
  size_t i;

  if (argc == 0) {
    return;
  }
  for (i = 0U; i < sizeof(k_cmds) / sizeof(k_cmds[0]); i++) {
    if (strcmp(argv[0], k_cmds[i].name) == 0) {
      k_cmds[i].fn(argc, argv);
      return;
    }
  }
  console_printf("unknown command '%s' - type 'help'\r\n", argv[0]);
}

/* ------------------------------------------------------------------------ */
/* Supervision                                                              */
/* ------------------------------------------------------------------------ */

static void probe_drivers(void) {
  uint8_t ax;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const tmc_axis_info_t *ti = tmc_axis_info(ax);
    TMC2240Status r;

    /* Only (re)configure a chip whose axis is parked in DISABLED: never
     * rewrite registers under an active axis (faults wait for 'clear'). */
    if ((ti == NULL) || ti->configured ||
        (axis_ctrl_status(ax)->state != AX_ST_DISABLED)) {
      continue;
    }
    r = tmc_axis_configure(ax, axis_ctrl_cfg(ax));
    if (r == TMC2240_OK) {
      LOG("[TMC] %c: TMC2240 #%u ready - %u mA run / %u mA hold / %u mA homing "
          "(range %u, GS %u), 1/%u step + MicroPlyer, StealthChop2%s, CoolStep "
          "%s%s",
          axis_name(ax), (unsigned)ax, (unsigned)ti->current.irun_ma,
          (unsigned)ti->current.ihold_ma, (unsigned)ti->current.ihome_ma,
          (unsigned)ti->current.range, (unsigned)ti->current.gs,
          (unsigned)axis_ctrl_cfg(ax)->tmc.microsteps,
          (axis_ctrl_cfg(ax)->tmc.stealth_max_mm_s > 0.0f) ? " + SpreadCycle"
                                                           : "",
          axis_ctrl_cfg(ax)->tmc.coolstep_enable ? "on" : "off",
          ((ti->gstat_at_init & 0x02U) != 0U)
              ? " (previous driver error acknowledged)"
              : "");
      g_probe_fail[ax] = 0U;
      axis_ctrl_set_driver_ready(ax, true);
    } else {
      if ((g_probe_fail[ax] % 20U) == 0U) {
        LOG("[TMC] %c: TMC2240 #%u not ready (%s) - VM (24 V) on? SPI1/CS "
            "wiring?",
            axis_name(ax), (unsigned)ax, tmc_status_name(r));
      }
      g_probe_fail[ax]++;
    }
  }

  /* Also probe MOTOR2_1 (TMC2240 #2 on CS2/PC6) if not yet configured */
  {
    const tmc_axis_info_t *ti2 = tmc_axis_info(2U);
    if ((ti2 != NULL) && !ti2->configured) {
      axis_cfg_t rot_cfg;
      TMC2240Status r2;
      rot_build_cfg(&rot_cfg);
      r2 = tmc_axis_configure(2U, &rot_cfg);
      if (r2 == TMC2240_OK) {
        (void)tmc_axis_read_mscnt(2U, &g_rot_last_mscnt);
        LOG("[TMC] MOTOR2_1: TMC2240 #2 ready - %u mA run / %u mA hold "
            "(range %u, GS %u), StealthChop2 + SpreadCycle > %.0f deg/s, "
            "GSTAT at init 0x%02X, MSCNT %u",
            (unsigned)ti2->current.irun_ma, (unsigned)ti2->current.ihold_ma,
            (unsigned)ti2->current.range, (unsigned)ti2->current.gs,
            (double)ROT_STEALTH_MAX_DEG_S, (unsigned)ti2->gstat_at_init,
            (unsigned)g_rot_last_mscnt);
        g_probe_fail_m2 = 0U;
      } else {
        if ((g_probe_fail_m2 % 20U) == 0U) {
          LOG("[TMC] MOTOR2_1: TMC2240 #2 not ready (%s)", tmc_status_name(r2));
        }
        g_probe_fail_m2++;
      }
    }
  }
}

/* A chip found unconfigured by any path (health poll, SG4 read, profile
 * write) takes its axis out of service at once: an active axis faults, an
 * idle one is parked in DISABLED, a faulted one stays FAULT until 'clear'
 * and then waits in DISABLED for probe_drivers() to re-initialise it. */
static void sync_driver_state(void) {
  uint8_t ax;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const tmc_axis_info_t *ti = tmc_axis_info(ax);
    if ((ti != NULL) && !ti->configured &&
        (axis_ctrl_status(ax)->state != AX_ST_DISABLED)) {
      axis_ctrl_set_driver_ready(ax, false);
    }
  }
}

static void poll_health(void) {
  const uint8_t ax = (uint8_t)(g_health_rr++ % TMC_AXIS_MAX);
  const tmc_axis_info_t *ti = tmc_axis_info(ax);
  const char name = (ax < APP_AXIS_COUNT) ? axis_name(ax) : 'R';
  tmc_health_t h;

  if ((ti == NULL) || !ti->configured) {
    return;
  }
  h = tmc_axis_poll_health(ax);
  switch (h) {
  case TMC_HEALTH_OK:
    g_warned[ax] = false;
    break;
  case TMC_HEALTH_WARN:
    if (!g_warned[ax]) {
      g_warned[ax] = true;
      LOG("[TMC] %c: warning -%s%s (DRV_STATUS 0x%08lX)", name,
          ti->otpw ? " over-temperature pre-warning" : "",
          ti->open_load ? " open load (motor wiring?)" : "",
          (unsigned long)ti->drv_status);
    }
    break;
  default:
    LOG("[TMC] %c: %s (SPI status 0x%02X, DRV_STATUS 0x%08lX) - driver stopped",
        name,
        (h == TMC_HEALTH_RESET) ? "chip reset (VM dropped?)"
        : (h == TMC_HEALTH_SPI) ? "SPI communication lost"
                                : "driver shut down (over-temperature/short)",
        (unsigned)ti->spi_status, (unsigned long)ti->drv_status);
    tmc_axis_mark_unconfigured(ax);
    if (ax < APP_AXIS_COUNT) {
      axis_ctrl_fault(ax,
                      (h == TMC_HEALTH_SPI) ? AX_FAULT_SPI : AX_FAULT_DRIVER);
      axis_ctrl_set_driver_ready(ax, false);
    } else {
      rot_driver_enable(false);
    }
    break;
  }
}

static void poll_adc(void) {
  const uint8_t ax = (uint8_t)(g_adc_rr++ % TMC_AXIS_MAX);
  const tmc_axis_info_t *ti = tmc_axis_info(ax);

  if ((ti == NULL) || !ti->configured) {
    return;
  }
  tmc_axis_poll_adc(ax);
  if ((ax >= APP_AXIS_COUNT) || !ti->adc_valid) {
    return;
  }
  if ((ti->temp_c10 >= APP_TEMP_WARN_C10) && !g_temp_warned[ax]) {
    char temp[12];
    print_c10(temp, sizeof(temp), ti->temp_c10);
    LOG("[TMC] %c: driver temperature %s - improve cooling or reduce current",
        axis_name(ax), temp);
    g_temp_warned[ax] = true;
  } else if (ti->temp_c10 < (APP_TEMP_WARN_C10 - 100)) {
    g_temp_warned[ax] = false;
  }
  if (ti->vm_mv < APP_VM_MIN_MV) {
    LOG("[TMC] %c: VM only %lu mV", axis_name(ax), (unsigned long)ti->vm_mv);
  }
}

static void watch_encoders(void) {
  uint8_t ax;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const encoder_info_t *ei = encoder_info(ax);
    if ((ei == NULL) || (ei->healthy == g_enc_was_ok[ax])) {
      continue;
    }
    g_enc_was_ok[ax] = ei->healthy;
    if (ei->healthy) {
      LOG("[ENC] %c: AS5600 ok (raw %u, AGC %u, magnitude %u%s%s)",
          axis_name(ax), (unsigned)ei->raw, (unsigned)ei->agc,
          (unsigned)ei->magnitude,
          (ei->status & AS5600_STATUS_MAGNET_LOW) ? ", magnet weak" : "",
          (ei->status & AS5600_STATUS_MAGNET_HIGH) ? ", magnet strong" : "");
    } else {
      LOG("[ENC] %c: AS5600 unavailable (%s) - running open loop, retrying",
          axis_name(ax), encoder_result_name(ei->last_result));
    }
  }
}

static void sequence(void) {
  uint8_t ax;
  uint8_t i;
  bool any_present = false;
  bool any_fault = false;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const axis_status_t *st = axis_ctrl_status(ax);
    if (st->state == AX_ST_DISABLED) {
      continue;
    }
    any_present = true;
    any_fault = any_fault || (st->state == AX_ST_FAULT);
  }
  if (any_fault && (g_sys != SYS_FAULT)) {
    for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
      g_home_pending[ax] = false;
      axis_ctrl_stop(ax); /* bring the healthy axis to a controlled stop */
    }
    set_sys(SYS_FAULT);
    LOG("[SYS] fix the cause, then press B1 or send 'clear' ('diag' for "
        "details)");
    return;
  }

  switch (g_sys) {
  case SYS_WAIT_DRIVERS:
    if (any_present) {
      set_sys(SYS_IDLE);
      LOG("[SYS] press B1 or type 'home' / 'home1' / 'jog' / 'rot' ('help' for "
          "commands)");
    }
    break;
  case SYS_IDLE:
    if ((APP_AUTOSTART != 0) && !g_autostart_done && any_present) {
      g_autostart_done = true;
      action_start();
    }
    break;
  case SYS_HOMING:
    for (i = 0U; i < APP_AXIS_COUNT; i++) {
      ax = k_home_order[i];
      if (!axis_present(ax)) {
        g_home_pending[ax] = false;
        continue;
      }
      if (axis_ctrl_is_busy(ax)) {
        return; /* one axis at a time */
      }
      if (g_home_pending[ax]) {
        const bool ok =
            g_home_single ? axis_ctrl_home_single(ax) : axis_ctrl_home(ax);
        g_home_pending[ax] = false;
        if (!ok) {
          LOG("[SYS] %c: cannot start homing in state %s", axis_name(ax),
              axis_ctrl_state_name(axis_ctrl_status(ax)->state));
        }
        return;
      }
    }
    if (g_cycle_after_home) {
      start_cycles();
    } else {
      bool all_homed = true;
      for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
        if (axis_present(ax) && !axis_ctrl_status(ax)->homed) {
          all_homed = false;
        }
      }
      set_sys(all_homed ? SYS_PAUSED : SYS_IDLE);
    }
    break;
  case SYS_RUNNING:
    for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
      const axis_status_t *st = axis_ctrl_status(ax);
      if (st->homed && (st->state == AX_ST_READY)) {
        (void)axis_ctrl_cycle(ax, g_mode);
      }
    }
    break;
  case SYS_PAUSED:
  case SYS_FAULT:
  default:
    break;
  }
}

/* ------------------------------------------------------------------------ */
/* Telemetry, LED, button                                                   */
/* ------------------------------------------------------------------------ */

static void telemetry(uint32_t now) {
  uint8_t ax;
  bool busy = false;

  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    busy = busy || axis_ctrl_is_busy(ax);
  }
  if ((g_log_level >= 1U) &&
      ((now - g_t_status) >=
       (busy ? APP_STATUS_PERIOD_MS : APP_IDLE_STATUS_MS))) {
    g_t_status = now;
    print_status();
  }
  if ((g_log_level >= 2U) && ((now - g_t_trace) >= APP_SG_TRACE_PERIOD_MS)) {
    g_t_trace = now;
    for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
      const axis_status_t *st = axis_ctrl_status(ax);
      if ((st->state == AX_ST_HOME_BACKOFF) ||
          (st->state == AX_ST_HOME_SEEK1) || (st->state == AX_ST_HOME_SEEK2) ||
          (st->state == AX_ST_BOUNCE_SEEK) || (st->state == AX_ST_JOG)) {
        console_printf("sg,%c,%lu,%.2f,%u,%.0f,%u,%d\r\n", axis_name(ax),
                       (unsigned long)now,
                       (double)axis_ctrl_steps_to_mm(ax, st->pos_steps),
                       (unsigned)st->sg, (double)st->sg_baseline,
                       (unsigned)st->sg_thr, (int)st->sg_flag);
      }
    }
  }
}

static void led_update(uint32_t now) {
  bool on;

  switch (g_sys) {
  case SYS_WAIT_DRIVERS:
    on = (now % 1000U) < 500U;
    break; /* 1 Hz */
  case SYS_IDLE:
    on = (now % 2000U) < 60U;
    break; /* heartbeat */
  case SYS_HOMING:
    on = (now % 250U) < 125U;
    break; /* 4 Hz */
  case SYS_RUNNING:
    on = true;
    break;
  case SYS_PAUSED:
    on = (now % 2000U) < 1000U;
    break; /* 0.5 Hz */
  case SYS_FAULT:
  default:
    on = (now % 100U) < 50U;
    break; /* 10 Hz */
  }
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void button_update(uint32_t now) {
  const bool pressed = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET;

  if (pressed != g_btn_raw) {
    g_btn_raw = pressed;
    g_btn_t_change = now;
  }
  if (((now - g_btn_t_change) >= 30U) && (g_btn_stable != g_btn_raw)) {
    g_btn_stable = g_btn_raw;
    if (g_btn_stable) {
      g_btn_t_press = now;
      g_btn_long = false;
    } else if (!g_btn_long) {
      if (g_sys == SYS_FAULT) {
        action_clear();
      } else if ((g_sys == SYS_RUNNING) || (g_sys == SYS_HOMING)) {
        action_stop();
      } else {
        action_start();
      }
    }
  }
  if (g_btn_stable && !g_btn_long &&
      ((now - g_btn_t_press) >= APP_BUTTON_LONG_MS)) {
    g_btn_long = true;
    action_off();
  }
}

/* ------------------------------------------------------------------------ */
/* Entry points                                                             */
/* ------------------------------------------------------------------------ */

static void banner(void) {
  uint8_t ax;

  console_printf(
      "\r\n==============================================================\r\n");
  console_printf(
      " [PROFILE] stallguard_cli (Interactive XZ Homing & SG4 CLI)\r\n");
  console_printf(" %s %s - XZ manipulator motion controller\r\n", FW_NAME,
                 FW_VERSION);
  console_printf(" STM32H723 @ %lu MHz (SKR Octopus Pro V1.1), 3x TMC2240 "
                 "(SPI1) + 2x AS5600 (I2C1, I2C4)\r\n",
                 (unsigned long)(SystemCoreClock / 1000000U));
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const axis_cfg_t *c = axis_ctrl_cfg(ax);
    console_printf(
        " %c: %.0f steps/mm, home %s first @ %.0f mm/s, cycle %.0f mm/s, %u/%u "
        "mA\r\n",
        c->name, (double)c->steps_per_mm, c->home_min_first ? "MIN" : "MAX",
        (double)c->home_speed_mm_s, (double)c->cycle_speed_mm_s,
        (unsigned)c->tmc.run_current_ma, (unsigned)c->tmc.home_current_ma);
  }
  console_printf(
      " R (MOTOR2_1): %.0f usteps/rev (%.4f deg/ustep), %u mA run, "
      "SpreadCycle > %.0f deg/s\r\n",
      (double)ROT_USTEPS_PER_REV, (double)ROT_DEG_PER_USTEP,
      (unsigned)ROT_RUN_CURRENT_MA, (double)ROT_STEALTH_MAX_DEG_S);
  console_printf(" console: USB-C CDC (XZ-MotionControls), USART2 115200, or "
                 "RTT terminal 0 - type 'help'\r\n");
  console_printf(
      "==============================================================\r\n");
}

void app_init(void) {
  static const TMC2240_SPIConfig_t spi_cfgs[TMC_AXIS_MAX] = {
      {&hspi1, TMC_CS0_GPIO_Port, TMC_CS0_Pin, 10U},
      {&hspi1, TMC_CS1_GPIO_Port, TMC_CS1_Pin, 10U},
      {&hspi1, TMC_CS2_GPIO_Port, TMC_CS2_Pin, 10U},
  };
  static const stepgen_hw_t step_hw[APP_AXIS_COUNT] = {
      {TIM2, TIM2_IRQn, TMC_STEP0_GPIO_Port, TMC_STEP0_Pin, TMC_DIR0_GPIO_Port,
       TMC_DIR0_Pin},
      {TIM5, TIM5_IRQn, TMC_STEP1_GPIO_Port, TMC_STEP1_Pin, TMC_DIR1_GPIO_Port,
       TMC_DIR1_Pin},
  };
  static const stepgen_hw_t rot_hw = {
      TIM23, TIM23_IRQn, TMC_STEP2_GPIO_Port, TMC_STEP2_Pin, TMC_DIR2_GPIO_Port,
      TMC_DIR2_Pin,
  };
  I2C_HandleTypeDef *const enc_buses[APP_AXIS_COUNT] = {&APP_AXIS0_ENCODER_I2C,
                                                        &APP_AXIS1_ENCODER_I2C};
  uint8_t ax;

  /* Power stages stay off (ENN high) until an axis is homed or moved. */
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    axis_hw_driver_enable(ax, false);
  }
  rot_driver_enable(false);
  dwt_ensure_started();
  cmd_linebuf_init(&g_line);
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    stepgen_init(ax, &step_hw[ax]);
    axis_ctrl_init(ax, &g_app_axis_cfg[ax]);
  }
  /* Enable 32-bit TIM23 for non-blocking Rotation Theta (MOTOR2_1) stepgen. */
  __HAL_RCC_TIM23_CLK_ENABLE();
  HAL_NVIC_SetPriority(TIM23_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM23_IRQn);
  stepgen_init(ROT_DRIVER_ID, &rot_hw);
  stepgen_set_vmin(ROT_DRIVER_ID, ROT_VMIN_DEG_S * ROT_USTEPS_PER_DEG);
  encoder_init(APP_AXIS_COUNT, enc_buses);
  console_init(&huart2);
  (void)SEGGER_RTT_ConfigUpBuffer(RTT_CH1_INDEX, "Telemetry", g_rtt_ch1_buf,
                                  sizeof(g_rtt_ch1_buf),
                                  SEGGER_RTT_MODE_NO_BLOCK_SKIP);
  banner();

  if (!tmc_axis_bus_init(spi_cfgs, TMC_AXIS_MAX)) {
    LOG("[TMC] SPI transport initialisation failed");
  }
  watch_encoders();
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    const encoder_info_t *ei = encoder_info(ax);
    if ((ei != NULL) && !ei->healthy) {
      LOG("[ENC] %c: AS5600 not available (%s) - check wiring/magnet; homing "
          "still works "
          "with StallGuard4 only",
          axis_name(ax), encoder_result_name(ei->last_result));
    }
  }
  g_sys = SYS_WAIT_DRIVERS;
  g_usb_was_connected = console_usb_connected();
  g_last_tick = HAL_GetTick();
  g_t_probe = g_last_tick - APP_DRIVER_PROBE_MS; /* probe immediately */
}

void app_run(void) {
  const uint32_t now = HAL_GetTick();
  const bool usb_conn = console_usb_connected();
  uint8_t ax;
  int c;

  console_poll();
  if (usb_conn && !g_usb_was_connected) {
    banner();
    print_status();
  }
  g_usb_was_connected = usb_conn;
  while ((c = console_getc()) >= 0) {
    if (cmd_linebuf_push(&g_line, (char)c)) {
      execute(g_line.buf);
    }
  }
  if (now == g_last_tick) {
    return;
  }
  g_last_tick = now;

  button_update(now);
  {
    const uint32_t enc_period =
        (g_rtt_stream_en && (g_rtt_period_ms < APP_ENCODER_PERIOD_MS))
            ? g_rtt_period_ms
            : APP_ENCODER_PERIOD_MS;
    if ((now - g_t_enc) >= enc_period) {
      g_t_enc = now;
      encoder_poll();
    }
  }
  if (g_rtt_stream_en && ((now - g_t_rtt) >= g_rtt_period_ms)) {
    g_t_rtt = now;
    rtt_telemetry_emit();
  }
  for (ax = 0U; ax < APP_AXIS_COUNT; ax++) {
    axis_ctrl_step(ax);
  }
  rot_step(now);
  sync_driver_state();
  if ((now - g_t_enc_diag) >= 125U) {
    g_t_enc_diag = now;
    encoder_poll_diag();
    watch_encoders();
  }
  if ((now - g_t_probe) >= APP_DRIVER_PROBE_MS) {
    g_t_probe = now;
    probe_drivers();
  }
  if ((now - g_t_health) >= (APP_HEALTH_PERIOD_MS / TMC_AXIS_MAX)) {
    g_t_health = now;
    poll_health();
  }
  if ((now - g_t_adc) >= (APP_ADC_PERIOD_MS / TMC_AXIS_MAX)) {
    g_t_adc = now;
    poll_adc();
  }
  sequence();
  telemetry(now);
  led_update(now);
}

/* ------------------------------------------------------------------------- */
/* Shared Core/ entry-point bindings (fw_app.h)                              */
/* ------------------------------------------------------------------------- */
#include "fw_app.h"

void fw_app_init(void) { app_init(); }

void fw_app_poll(void) { app_run(); }

void fw_app_tim_irq(uint8_t motor) { stepgen_irq_handler(motor); }

bool fw_app_usart2_irq(void) { return false; }

void fw_app_error_handler(void) {
  HAL_GPIO_WritePin(TMC_STEP0_GPIO_Port, TMC_STEP0_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(TMC_STEP1_GPIO_Port, TMC_STEP1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(TMC_STEP2_GPIO_Port, TMC_STEP2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(TMC_ENN0_GPIO_Port, TMC_ENN0_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TMC_ENN1_GPIO_Port, TMC_ENN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TMC_ENN2_GPIO_Port, TMC_ENN2_Pin, GPIO_PIN_SET);
}
