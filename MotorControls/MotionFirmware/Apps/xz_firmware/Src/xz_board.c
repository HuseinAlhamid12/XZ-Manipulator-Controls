#include "xz_board.h"

/*
 * STM32H723 board port of XZ-Firmware (see xz_board.h, ARCHITECTURE.md).
 *
 * Hardware index (stepgen / TMC2240 / fw_app_tim_irq) vs. core axis:
 *   hw 0 = Z : TIM2,  TMC2240 #0 (CS0 PD11), AS5600 on I2C4 (PB6/PB7)
 *   hw 1 = X : TIM5,  TMC2240 #1 (CS1 PC4),  AS5600 on I2C1 (PB8/PB9)
 *   hw 2 = R : TIM23, TMC2240 #2 (CS2 PC6),  open loop
 *
 * Execution contexts:
 *   - main superloop (fw_app_poll): every core call, SPI, I2C, homing FSMs,
 *     encoder unwrap, USB-CDC, watchdog kick;
 *   - TIM2/TIM5/TIM23 ISRs: stepgen pulse generation only;
 *   - USART2 ISR: byte RX ring producer / frame TX slot consumer;
 *   - EXTI15_10 ISR (E-Stop): halts step generation and forces safe outputs.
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
#pragma GCC diagnostic ignored "-Wdouble-promotion"
#endif
#include "app_config.h"
#include "as5600.h"
#include "as5600_lut.h"
#include "as5600_lut_store.h"
#include "as5600_stm32_flash.h"
#include "as5600_stm32_hal.h"
#include "stall_detect.h"
#include "stepgen.h"
#include "tmc_axis.h"
#include "usb_cdc_port.h"
#include "SEGGER_RTT.h"

#include <inttypes.h>
#include <stdio.h>

#include <math.h>
#include <string.h>
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

/* Core headers last: xz_types.h poisons heap identifiers. */
#include "xz_config.h"
#include "xz_protocol.h"
#include "xz_safety_io.h"
#include "xz_sequencer.h"
#include "xz_watchdog.h"

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c4;
extern SPI_HandleTypeDef hspi1;

/* ---- Constants ------------------------------------------------------------ */

#define HW_Z        0U
#define HW_X        1U
#define HW_R        2U
#define HW_COUNT    3U
#define ENC_COUNT   2U  /* indexed by xz_axis_t: X = 0, Z = 1 */

_Static_assert(HW_COUNT <= STEPGEN_MAX_AXES, "stepgen must cover X, Z and R");
_Static_assert(HW_COUNT <= TMC_AXIS_MAX, "tmc_axis must cover X, Z and R");
_Static_assert(((uint32_t)XZ_AXIS_X < ENC_COUNT) && ((uint32_t)XZ_AXIS_Z < ENC_COUNT),
               "encoder table is indexed by xz_axis_t");

#define BOARD_MICROSTEPS        (XZ_USTEPS_PER_REV / XZ_BOARD_MOTOR_FULLSTEPS)
_Static_assert((XZ_USTEPS_PER_REV % XZ_BOARD_MOTOR_FULLSTEPS) == 0U,
               "usteps per rev must be a whole multiple of the full steps");
_Static_assert((BOARD_MICROSTEPS >= 1U) && (BOARD_MICROSTEPS <= 256U)
                   && ((BOARD_MICROSTEPS & (BOARD_MICROSTEPS - 1U)) == 0U),
               "TMC2240 MRES needs a power-of-two microstep count <= 256");

#define ENC_COUNTS_PER_REV      4096
#define ENC_HALF_REV            2048
#define ENC_COUNTS_PER_STEP     ((float)ENC_COUNTS_PER_REV / (float)XZ_USTEPS_PER_REV)
#define ENC_RATIO_TOL           0.35f  /* homing retract ratio acceptance (+/-35 %) */
#define ENC_DUAL_TIMEOUT_MS     2U
#define ENC_HEALTH_TIMEOUT_MS   5U     /* 3 sequential reads at 100 kHz ~ 1.2 ms */
#define ENC_CONFIG_TIMEOUT_MS   10U
#define FOLLOW_HITS             3U
#define I2C_RECOVER_CLOCKS      9U

#define R_STEPS_PER_DEG         ((float)XZ_USTEPS_PER_REV / 360.0f)
#define R_STEALTH_MAX_DEG_S     120.0f

#define TMC_SPI_TIMEOUT_MS      10U
#define TMC_BUS_SETTLE_MS       10U

#define UART_RX_CAPACITY        256U
#define UART_TX_SLOTS           4U
_Static_assert((UART_RX_CAPACITY & (UART_RX_CAPACITY - 1U)) == 0U,
               "UART RX ring capacity must be a power of two");
_Static_assert((UART_TX_SLOTS & (UART_TX_SLOTS - 1U)) == 0U,
               "UART TX slot count must be a power of two");
_Static_assert(XZ_REPLY_MAX_LEN <= UINT16_MAX, "reply length must fit a TX slot length");
#define USB_RX_CHUNK            64U
#define USB_RX_CHUNKS_PER_POLL  8U

#define UART_ERROR_FLAGS        (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)
#define UART_ERROR_CLEAR        (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF)

/* IWDG1 (RM0468 sec. 46): LSI 32 kHz / 32 = 1 kHz, reload 1000 -> ~1 s. */
#define IWDG_KEY_START          0xCCCCU
#define IWDG_KEY_UNLOCK         0x5555U
#define IWDG_KEY_RELOAD         0xAAAAU
#define IWDG_PR_DIV32           0x03U
#define IWDG_RELOAD_1S          1000U
#define IWDG_SR_BUSY            (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)
#define IWDG_SR_TIMEOUT_MS      50U

/* Heartbeat LED (LD2 / PD15) patterns. */
#define LED_READY_PERIOD_MS     1000U  /* 1 Hz */
#define LED_ACTIVE_PERIOD_MS    250U   /* 4 Hz */
#define LED_FAULT_PERIOD_MS     100U   /* 10 Hz */
#define LED_IDLE_PERIOD_MS      2000U
#define LED_IDLE_ON_MS          60U

#define US_PER_S                1000000U
#define RTT_LINE_MAX            512U

/* ---- Types ------------------------------------------------------------------ */

typedef enum {
    HOME_IDLE = 0,
    HOME_PREP,       /* energized at homing current, StealthChop AT#1 standstill */
    HOME_BACKOFF,    /* move away from the home end */
    HOME_SEEK_MIN,   /* StallGuard4 seek towards the home (MIN) end */
    HOME_SETTLE_MIN,
    HOME_RETRACT_MIN,
    HOME_SEEK_MAX,   /* two-end only: seek the far (MAX) end */
    HOME_SETTLE_MAX,
    HOME_RETRACT_MAX,
    HOME_REF_SETTLE  /* standstill before the frame/encoder reference is taken */
} home_state_t;

typedef enum {
    SEEK_RUN = 0,
    SEEK_STALL,
    SEEK_LIMIT,
    SEEK_TIMEOUT,
    SEEK_ERROR,
    SEEK_ENDED
} seek_result_t;

typedef struct {
    GPIO_TypeDef *enn_port;
    uint16_t enn_pin;
    GPIO_TypeDef *step_port;
    uint16_t step_pin;
} motor_pins_t;

typedef struct {
    axis_cfg_t cfg;           /* app_config.c tuning rescaled to XZ microstepping */
    float run_speed;          /* steps/s */
    float run_accel;          /* steps/s^2 */
    int32_t span_steps;       /* nominal travel (XZ_*_HOME_SPAN_01MM) */
    int32_t span_tol_steps;   /* two-end calibration acceptance */
    int32_t travel_steps;     /* calibrated hard travel [0, travel] */
    bool two_end;
    bool enabled;             /* ENN driven LOW */
    bool homed;
    bool fault_latched;       /* home failure, limit hit or step loss */

    home_state_t home;
    uint32_t t_state;
    uint32_t t_seek;
    uint32_t t_sg_poll;
    uint32_t t_cruise;
    bool cruising;
    bool thr_checked;
    bool thr_raised;
    stall_det_t sd;
    int32_t p_min;
    int32_t p_max;
    int32_t retract_pos;
    int64_t retract_counts;
    bool retract_enc_ok;
    uint32_t retract_epoch;

    bool enc_cal;             /* encoder sign/ratio verified at homing */
    int8_t enc_sign;
    uint32_t cal_epoch;
    int32_t ref_pos;
    int64_t ref_counts;
    uint8_t follow_hits;
} board_axis_t;

typedef struct {
    as5600_t dev;
    as5600_stm32_hal_t port;
    as5600_lut_t lut;
    I2C_HandleTypeDef *bus;
    uint8_t hw;               /* stepgen axis whose motor carries the magnet */
    bool configured;
    bool seeded;
    uint16_t last_raw;
    int64_t total_counts;     /* multi-turn unwrap; snapshot under PRIMASK */
    int32_t pos_at_sample;    /* stepgen position latched just before the read */
    uint32_t epoch;           /* increments whenever continuity is lost */
    uint32_t last_ok_ms;
    uint32_t last_cycles;
    uint32_t max_gap_us;
    uint32_t errors;
    uint32_t health_ms;
    uint8_t status;
    uint8_t agc;
    bool health_seen;
} board_enc_t;

typedef struct {
    int64_t total_counts;
    int64_t ref_counts;
    uint32_t max_gap_us;
    uint32_t health_ms;
    uint8_t status;
    uint8_t agc;
    bool health_seen;
} enc_snapshot_t;

/* ---- Static hardware tables ---------------------------------------------- */

static const motor_pins_t k_motor_pins[HW_COUNT] = {
    [HW_Z] = {TMC_ENN0_GPIO_Port, TMC_ENN0_Pin, TMC_STEP0_GPIO_Port, TMC_STEP0_Pin},
    [HW_X] = {TMC_ENN1_GPIO_Port, TMC_ENN1_Pin, TMC_STEP1_GPIO_Port, TMC_STEP1_Pin},
    [HW_R] = {TMC_ENN2_GPIO_Port, TMC_ENN2_Pin, TMC_STEP2_GPIO_Port, TMC_STEP2_Pin},
};

static const stepgen_hw_t k_stepgen_hw[HW_COUNT] = {
    [HW_Z] = {TIM2, TIM2_IRQn, TMC_STEP0_GPIO_Port, TMC_STEP0_Pin, TMC_DIR0_GPIO_Port,
              TMC_DIR0_Pin},
    [HW_X] = {TIM5, TIM5_IRQn, TMC_STEP1_GPIO_Port, TMC_STEP1_Pin, TMC_DIR1_GPIO_Port,
              TMC_DIR1_Pin},
    [HW_R] = {TIM23, TIM23_IRQn, TMC_STEP2_GPIO_Port, TMC_STEP2_Pin, TMC_DIR2_GPIO_Port,
              TMC_DIR2_Pin},
};

/* ---- State ------------------------------------------------------------------ */

static board_axis_t g_axes[HW_COUNT];
static board_enc_t g_enc[ENC_COUNT];

static xz_config_t g_cfg;
static xz_seq_t g_seq;
static xz_plc_in_t g_plc;
static xz_wdg_t g_wdg;
static xz_proto_parser_t g_parser_usb;
static xz_proto_parser_t g_parser_uart;
static bool g_usb_ok;
static bool g_initialized;

static uint32_t g_last_tick_ms;
static uint32_t g_t_enc_ms;
static uint32_t g_t_enc_health_ms;
static uint32_t g_t_tmc_health_ms;
static uint32_t g_t_tmc_probe_ms;
static uint8_t g_enc_health_rr;
static uint8_t g_tmc_health_rr;
static uint32_t g_cycles_per_us = 1U;
static char g_rtt_line[RTT_LINE_MAX];
static uint32_t g_t_rtt_stat_ms;
static xz_state_t g_rtt_last_state;
static uint32_t g_rtt_last_faults;
static bool g_rtt_last_plc;
static bool g_rtt_last_vac;
static bool g_rtt_last_estop;
static uint32_t g_rtt_drops;

/* E-Stop: set by EXTI ISR, consumed by the main loop. */
static volatile bool g_estop_latched;

/* USART2 RX ring (ISR producer, main consumer). */
static uint8_t g_uart_rx_buf[UART_RX_CAPACITY];
static volatile uint32_t g_uart_rx_head;
static volatile uint32_t g_uart_rx_tail;
static volatile uint32_t g_uart_rx_drops;
static volatile uint32_t g_uart_overruns;

/* USART2 TX frame slots (main producer, ISR consumer). */
static uint8_t g_uart_tx_slot[UART_TX_SLOTS][XZ_REPLY_MAX_LEN];
static uint16_t g_uart_tx_len[UART_TX_SLOTS];
static volatile uint32_t g_uart_tx_head;
static volatile uint32_t g_uart_tx_tail;
static uint32_t g_uart_tx_pos; /* ISR only */

/* ---- Small helpers ------------------------------------------------------- */

static uint32_t elapsed_ms(uint32_t now_ms, uint32_t since_ms)
{
    return (uint32_t)(now_ms - since_ms);
}

static uint32_t irq_save(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void pin_write(GPIO_TypeDef *port, uint16_t pin, bool high)
{
    port->BSRR = high ? (uint32_t)pin : ((uint32_t)pin << 16U);
}

static bool pin_read(const GPIO_TypeDef *port, uint16_t pin)
{
    return (port->IDR & (uint32_t)pin) != 0U;
}

static int32_t round_to_i32(float x)
{
    return (x >= 0.0f) ? (int32_t)(x + 0.5f) : (int32_t)(x - 0.5f);
}

static int32_t sat_add(int32_t a, int32_t b)
{
    const int64_t s = (int64_t)a + (int64_t)b;
    if (s > (int64_t)INT32_MAX) {
        return INT32_MAX;
    }
    if (s < (int64_t)INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)s;
}

static int32_t mm_to_steps(const board_axis_t *a, float mm)
{
    return round_to_i32(mm * a->cfg.steps_per_mm);
}

static bool estop_pin_active(void)
{
    return !pin_read(B1_GPIO_Port, B1_Pin); /* PG15, pull-up, active LOW */
}

static bool estop_any(void)
{
    return g_estop_latched || estop_pin_active();
}

static bool driver_configured(uint8_t hw)
{
    const tmc_axis_info_t *info = tmc_axis_info(hw);
    return (info != NULL) && info->configured;
}

static board_enc_t *enc_for_hw(uint8_t hw)
{
    if (hw == HW_X) {
        return &g_enc[XZ_AXIS_X];
    }
    if (hw == HW_Z) {
        return &g_enc[XZ_AXIS_Z];
    }
    return NULL;
}

static bool enc_fresh(const board_enc_t *e, uint32_t now_ms)
{
    return e->configured && e->seeded
        && (elapsed_ms(now_ms, e->last_ok_ms) < XZ_BOARD_ENC_STALE_MS);
}

static bool hw_index(xz_axis_t axis, uint8_t *hw)
{
    switch (axis) {
    case XZ_AXIS_X:
        *hw = HW_X;
        return true;
    case XZ_AXIS_Z:
        *hw = HW_Z;
        return true;
    case XZ_AXIS_R:
        *hw = HW_R;
        return true;
    default:
        return false;
    }
}

/* ---- Fail-safe outputs ------------------------------------------------------ */

/* Drive every power output to its safe level through atomic BSRR writes. */
static void safe_levels_bsrr(void)
{
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        pin_write(k_motor_pins[hw].enn_port, k_motor_pins[hw].enn_pin, true);
    }
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        pin_write(k_motor_pins[hw].step_port, k_motor_pins[hw].step_pin, false);
    }
    pin_write(XZ_VACUUM_GPIO_Port, XZ_VACUUM_Pin, false);
    pin_write(XZ_PLC_READY_GPIO_Port, XZ_PLC_READY_Pin, false);
    __DSB();
}

/*
 * Boot / fault entry: clock every safety GPIO port, latch safe output levels
 * into ODR first (no glitch when the mode switches to output), configure the
 * pins, then re-assert the safe levels.
 */
static void force_safe_outputs(void)
{
    XZ_VACUUM_GPIO_CLK_ENABLE();
    XZ_PLC_READY_GPIO_CLK_ENABLE();
    XZ_PLC_IN_GPIO_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    safe_levels_bsrr();

    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        g.Pin = k_motor_pins[hw].enn_pin;
        HAL_GPIO_Init(k_motor_pins[hw].enn_port, &g);
    }
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        g.Pin = k_motor_pins[hw].step_pin;
        HAL_GPIO_Init(k_motor_pins[hw].step_port, &g);
    }
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = XZ_PLC_READY_Pin;
    HAL_GPIO_Init(XZ_PLC_READY_GPIO_Port, &g);
    g.Pin = XZ_VACUUM_Pin;
    HAL_GPIO_Init(XZ_VACUUM_GPIO_Port, &g);
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    g.Pin = XZ_PLC_IN_Pin;
    HAL_GPIO_Init(XZ_PLC_IN_GPIO_Port, &g);

    safe_levels_bsrr();
}

static void driver_enable(uint8_t hw, bool enable)
{
    /* Never re-energize while an E-Stop is pending or held. */
    const uint32_t primask = irq_save();
    const bool on = enable && !estop_any();
    pin_write(k_motor_pins[hw].enn_port, k_motor_pins[hw].enn_pin, !on);
    g_axes[hw].enabled = on;
    irq_restore(primask);
}

/* ---- Configuration ------------------------------------------------------- */

static void build_axis_cfg(axis_cfg_t *out, const axis_cfg_t *base, float steps_per_mm,
                           bool invert_dir, int32_t span_01mm)
{
    *out = *base;
    const float scale = steps_per_mm / base->steps_per_mm;
    const float span_mm = (float)span_01mm / 10.0f;
    out->steps_per_mm = steps_per_mm;
    out->vmin_steps_s = base->vmin_steps_s * scale;
    out->enc_counts_per_step = ENC_COUNTS_PER_STEP;
    out->enc_follow_err_steps = base->enc_follow_err_steps * scale;
    out->max_travel_mm = span_mm + (float)XZ_BOARD_SEEK_EXTRA_MM;
    out->seek_timeout_ms = (uint32_t)(out->max_travel_mm / out->home_speed_mm_s * 1000.0f)
        + (uint32_t)out->home_prep_ms + 2000U;
    out->tmc.microsteps = (uint16_t)BOARD_MICROSTEPS;
    out->tmc.invert_dir = invert_dir;
}

static void init_linear_axis(uint8_t hw, const axis_cfg_t *base, int32_t steps_per_01mm,
                             bool invert_dir, int32_t span_01mm, bool two_end,
                             float speed_mm_s, float accel_mm_s2)
{
    board_axis_t *a = &g_axes[hw];
    build_axis_cfg(&a->cfg, base, (float)steps_per_01mm * 10.0f, invert_dir, span_01mm);
    a->run_speed = speed_mm_s * a->cfg.steps_per_mm;
    a->run_accel = accel_mm_s2 * a->cfg.steps_per_mm;
    a->span_steps = span_01mm * steps_per_01mm;
    a->span_tol_steps = (int32_t)XZ_BOARD_HOME_SPAN_TOL_01MM * steps_per_01mm;
    a->two_end = two_end;
    if (!two_end) {
        /* Single-end axis (Z): the backoff would jog away from the home end
         * (toward the conveyor) before the first seek. Seek directly instead. */
        a->cfg.home_backoff_mm = 0.0f;
    }
}

static void init_axes(void)
{
    static const board_axis_t zero_axis = {0};
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        g_axes[hw] = zero_axis;
    }
    init_linear_axis(HW_Z, &g_app_axis_cfg[APP_AXIS_Z], XZ_Z_STEPS_PER_01MM,
                     XZ_BOARD_Z_INVERT_DIR != 0, XZ_Z_HOME_SPAN_01MM,
                     XZ_BOARD_Z_HOME_TWO_END != 0, (float)XZ_BOARD_Z_SPEED_MM_S,
                     (float)XZ_BOARD_Z_ACCEL_MM_S2);
    init_linear_axis(HW_X, &g_app_axis_cfg[APP_AXIS_X], XZ_X_STEPS_PER_01MM,
                     XZ_BOARD_X_INVERT_DIR != 0, XZ_X_HOME_SPAN_01MM,
                     XZ_BOARD_X_HOME_TWO_END != 0, (float)XZ_BOARD_X_SPEED_MM_S,
                     (float)XZ_BOARD_X_ACCEL_MM_S2);

    /* R: X tuning as template ("mm" = degrees), like stallguard_cli rot_build_cfg. */
    board_axis_t *r = &g_axes[HW_R];
    build_axis_cfg(&r->cfg, &g_app_axis_cfg[APP_AXIS_X], R_STEPS_PER_DEG,
                   XZ_BOARD_R_INVERT_DIR != 0, 0);
    r->cfg.name = 'R';
    r->cfg.vmin_steps_s = (float)XZ_BOARD_R_VMIN_DEG_S * R_STEPS_PER_DEG;
    r->cfg.tmc.run_current_ma = (uint16_t)XZ_BOARD_R_RUN_CURRENT_MA;
    r->cfg.tmc.stealth_max_mm_s = R_STEALTH_MAX_DEG_S;
    r->run_speed = (float)XZ_BOARD_R_SPEED_DEG_S * R_STEPS_PER_DEG;
    r->run_accel = (float)XZ_BOARD_R_ACCEL_DEG_S2 * R_STEPS_PER_DEG;
}

static void stepgen_reset_axis(uint8_t hw)
{
    stepgen_init(hw, &k_stepgen_hw[hw]);
    stepgen_set_vmin(hw, g_axes[hw].cfg.vmin_steps_s);
}

/* ---- TMC2240 supervision ------------------------------------------------------ */

static void tmc_probe(void)
{
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        const board_axis_t *a = &g_axes[hw];
        /* Only rewrite registers of a de-energized, idle driver. */
        if (!driver_configured(hw) && !a->enabled && (a->home == HOME_IDLE)
            && !stepgen_busy(hw)) {
            (void)tmc_axis_configure(hw, &a->cfg);
        }
    }
}

static void axis_stop_unsafe(uint8_t hw)
{
    stepgen_halt(hw);
    driver_enable(hw, false);
    g_axes[hw].homed = false;
    g_axes[hw].enc_cal = false;
}

static void home_fail(uint8_t hw)
{
    board_axis_t *a = &g_axes[hw];
    axis_stop_unsafe(hw);
    a->home = HOME_IDLE;
    a->fault_latched = true;
}

static void tmc_health_poll(void)
{
    const uint8_t hw = (uint8_t)(g_tmc_health_rr % HW_COUNT);
    g_tmc_health_rr = (uint8_t)((g_tmc_health_rr + 1U) % HW_COUNT);
    if (!driver_configured(hw)) {
        return;
    }
    const tmc_health_t h = tmc_axis_poll_health(hw);
    switch (h) {
    case TMC_HEALTH_OK:
    case TMC_HEALTH_WARN:
        break;
    case TMC_HEALTH_SPI:
    case TMC_HEALTH_RESET:
    case TMC_HEALTH_FAULT:
        tmc_axis_mark_unconfigured(hw);
        if (g_axes[hw].home != HOME_IDLE) {
            home_fail(hw);
        } else {
            axis_stop_unsafe(hw);
        }
        break;
    default:
        tmc_axis_mark_unconfigured(hw);
        home_fail(hw);
        break;
    }
}

/* ---- AS5600 encoders ---------------------------------------------------------- */

static void i2c_recover_bus(I2C_HandleTypeDef *bus, uint16_t scl_pin, uint16_t sda_pin)
{
    (void)HAL_I2C_DeInit(bus);
    HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, sda_pin, GPIO_PIN_SET);
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = scl_pin;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = sda_pin;
    HAL_GPIO_Init(GPIOB, &g);
    /* Clock out a slave stuck mid-byte, then issue a STOP (boot only). */
    for (uint32_t i = 0U; (i < I2C_RECOVER_CLOCKS)
                          && (HAL_GPIO_ReadPin(GPIOB, sda_pin) == GPIO_PIN_RESET); ++i) {
        HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_SET);
        HAL_Delay(1U);
    }
    HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, sda_pin, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, sda_pin, GPIO_PIN_SET);
    HAL_Delay(1U);
    (void)HAL_I2C_Init(bus);
}

static void encoder_init_one(board_enc_t *e, I2C_HandleTypeDef *bus, uint8_t hw,
                             uint8_t store_axis, uint16_t scl_pin, uint16_t sda_pin)
{
    e->bus = bus;
    e->hw = hw;
    if ((as5600_lut_store_load(as5600_stm32_flash_ops(), store_axis, &e->lut) != AS5600_OK)
        || !as5600_lut_is_monotone(&e->lut)) {
        as5600_lut_reset(&e->lut); /* identity until a Sector 3 LUT is saved */
    }
    i2c_recover_bus(bus, scl_pin, sda_pin);
    as5600_config_t profile;
    as5600_config_t readback;
    (void)as5600_default_config(&profile);
    profile.slow_filter = AS5600_SLOW_FILTER_2X;
    e->configured = (as5600_stm32_hal_init(&e->dev, &e->port, bus, NULL) == AS5600_OK)
        && (as5600_write_config(&e->dev, &profile, ENC_CONFIG_TIMEOUT_MS) == AS5600_OK)
        && (as5600_read_config(&e->dev, &readback, ENC_CONFIG_TIMEOUT_MS) == AS5600_OK)
        && (readback.slow_filter == AS5600_SLOW_FILTER_2X)
        && (readback.power == AS5600_POWER_NORMAL) && !readback.watchdog;
    as5600_stm32_hal_set_pointer_cache(&e->port, true);
}

static void encoders_init(void)
{
    static const board_enc_t zero_enc = {0};
    g_enc[XZ_AXIS_X] = zero_enc;
    g_enc[XZ_AXIS_Z] = zero_enc;
    encoder_init_one(&g_enc[XZ_AXIS_X], &hi2c1, HW_X, AS5600_LUT_STORE_AXIS_X, GPIO_PIN_8,
                     GPIO_PIN_9);
    encoder_init_one(&g_enc[XZ_AXIS_Z], &hi2c4, HW_Z, AS5600_LUT_STORE_AXIS_Z, GPIO_PIN_6,
                     GPIO_PIN_7);
}

/* Delay-tolerant following-error watchdog (AS5600 vs. emitted steps). */
static void follow_check(const board_enc_t *e)
{
    board_axis_t *a = &g_axes[e->hw];
    if (!a->homed || !a->enc_cal || (a->cal_epoch != e->epoch)) {
        a->follow_hits = 0U;
        return;
    }
    const float cps = ENC_COUNTS_PER_STEP;
    const int64_t dc64 = e->total_counts - a->ref_counts;
    const int64_t ds64 = (int64_t)e->pos_at_sample - (int64_t)a->ref_pos;
    const float err = (float)dc64 - ((float)a->enc_sign * (float)ds64 * cps);
    const float lag_s = (a->cfg.enc_lag_ms + a->cfg.enc_lag_tol_ms) * 0.001f;
    const float limit = (a->cfg.enc_follow_err_steps * cps)
        + (fabsf(stepgen_velocity(e->hw)) * cps * lag_s);
    if (fabsf(err) <= limit) {
        a->follow_hits = 0U;
        return;
    }
    ++a->follow_hits;
    if (a->follow_hits >= FOLLOW_HITS) {
        axis_stop_unsafe(e->hw);
        a->fault_latched = true; /* step loss */
    }
}

static void encoder_accept(board_enc_t *e, uint16_t raw, int32_t pos, uint32_t now_ms)
{
    const uint16_t corrected = as5600_lut_apply(&e->lut, raw);
    const uint32_t cycles = DWT->CYCCNT;
    if (e->seeded) {
        int32_t d = (int32_t)corrected - (int32_t)e->last_raw;
        if (d > ENC_HALF_REV) {
            d -= ENC_COUNTS_PER_REV;
        } else if (d < -ENC_HALF_REV) {
            d += ENC_COUNTS_PER_REV;
        } else {
            /* within half a revolution */
        }
        const uint32_t gap_us = (uint32_t)(cycles - e->last_cycles) / g_cycles_per_us;
        const uint32_t primask = irq_save();
        e->total_counts += (int64_t)d;
        if (gap_us > e->max_gap_us) {
            e->max_gap_us = gap_us;
        }
        irq_restore(primask);
    } else {
        e->seeded = true;
    }
    e->last_raw = corrected;
    e->last_cycles = cycles;
    e->pos_at_sample = pos;
    e->last_ok_ms = now_ms;
    follow_check(e);
}

static void encoder_check_stale(board_enc_t *e, uint32_t now_ms)
{
    if (e->seeded && (elapsed_ms(now_ms, e->last_ok_ms) >= XZ_BOARD_ENC_STALE_MS)) {
        e->seeded = false; /* unwrap continuity lost */
        ++e->epoch;
    }
}

static void encoder_service(uint32_t now_ms)
{
    board_enc_t *ex = &g_enc[XZ_AXIS_X];
    board_enc_t *ez = &g_enc[XZ_AXIS_Z];
    if (ex->configured && ez->configured) {
        const int32_t pos_x = stepgen_position(ex->hw);
        const int32_t pos_z = stepgen_position(ez->hw);
        uint16_t raw_x = 0U;
        uint16_t raw_z = 0U;
        if (as5600_stm32_hal_read_raw_dual_concurrent(&ex->port, &ez->port, &raw_x, &raw_z,
                                                      ENC_DUAL_TIMEOUT_MS) == AS5600_OK) {
            encoder_accept(ex, raw_x, pos_x, now_ms);
            encoder_accept(ez, raw_z, pos_z, now_ms);
        } else {
            ++ex->errors;
            ++ez->errors;
        }
    } else {
        for (uint32_t i = 0U; i < ENC_COUNT; ++i) {
            board_enc_t *e = &g_enc[i];
            if (!e->configured) {
                continue;
            }
            const int32_t pos = stepgen_position(e->hw);
            uint16_t raw = 0U;
            if (as5600_read_raw_angle(&e->dev, &raw, ENC_DUAL_TIMEOUT_MS) == AS5600_OK) {
                encoder_accept(e, raw, pos, now_ms);
            } else {
                ++e->errors;
            }
        }
    }
    encoder_check_stale(ex, now_ms);
    encoder_check_stale(ez, now_ms);
}

static void encoder_health_poll(uint32_t now_ms)
{
    board_enc_t *e = &g_enc[g_enc_health_rr % ENC_COUNT];
    g_enc_health_rr = (uint8_t)((g_enc_health_rr + 1U) % ENC_COUNT);
    if (!e->configured) {
        return;
    }
    as5600_diagnostics_t diag;
    if (as5600_read_diagnostics(&e->dev, &diag, ENC_HEALTH_TIMEOUT_MS) == AS5600_OK) {
        const uint32_t primask = irq_save();
        e->status = diag.status;
        e->agc = diag.agc;
        e->health_ms = now_ms;
        e->health_seen = true;
        irq_restore(primask);
    } else {
        ++e->errors;
    }
}

static void encoder_snapshot(const board_enc_t *e, const board_axis_t *a, enc_snapshot_t *out)
{
    const uint32_t primask = irq_save();
    out->total_counts = e->total_counts;
    out->ref_counts = a->ref_counts;
    out->max_gap_us = e->max_gap_us;
    out->health_ms = e->health_ms;
    out->status = e->status;
    out->agc = e->agc;
    out->health_seen = e->health_seen;
    irq_restore(primask);
}

/* ---- StallGuard4 homing ------------------------------------------------------- */

static void home_enter(board_axis_t *a, home_state_t next, uint32_t now_ms)
{
    a->home = next;
    a->t_state = now_ms;
}

static void seek_arm(board_axis_t *a, uint32_t now_ms)
{
    a->cruising = false;
    a->t_seek = now_ms;
    a->t_sg_poll = now_ms;
    a->thr_checked = false;
    stall_det_reset(&a->sd, &a->cfg.stall);
}

static bool restore_static_threshold(uint8_t hw)
{
    board_axis_t *a = &g_axes[hw];
    if (!a->thr_raised) {
        return true;
    }
    if (tmc_axis_set_sg_threshold(hw, a->cfg.tmc.sg4_thrs_home) != AXIS_HW_OK) {
        return false;
    }
    a->thr_raised = false;
    return true;
}

static bool seek_begin(uint8_t hw, int8_t dir, uint32_t now_ms)
{
    board_axis_t *a = &g_axes[hw];
    if (estop_any()) {
        return false;
    }
    const int32_t pos = stepgen_position(hw);
    const int32_t span = mm_to_steps(a, a->cfg.max_travel_mm);
    if (!restore_static_threshold(hw)) {
        return false;
    }
    stepgen_set_limits(hw, (dir < 0) ? sat_add(pos, -span) : INT32_MIN,
                       (dir > 0) ? sat_add(pos, span) : INT32_MAX);
    (void)stepgen_take_limit_hit(hw);
    seek_arm(a, now_ms);
    stepgen_run(hw, dir, a->cfg.home_speed_mm_s * a->cfg.steps_per_mm,
                a->cfg.home_accel_mm_s2 * a->cfg.steps_per_mm);
    return true;
}

static seek_result_t seek_poll(uint8_t hw, uint32_t now_ms)
{
    board_axis_t *a = &g_axes[hw];
    if (stepgen_take_limit_hit(hw)) {
        return SEEK_LIMIT;
    }
    if (!stepgen_busy(hw)) {
        return SEEK_ENDED;
    }
    if (elapsed_ms(now_ms, a->t_seek) > a->cfg.seek_timeout_ms) {
        return SEEK_TIMEOUT;
    }
    if (!a->cruising && stepgen_at_cruise(hw)) {
        a->cruising = true;
        a->t_cruise = now_ms;
    }
    if (elapsed_ms(now_ms, a->t_sg_poll) < (uint32_t)a->cfg.sg_poll_ms) {
        return SEEK_RUN;
    }
    a->t_sg_poll = now_ms;
    uint16_t sg = 0U;
    bool flag = false;
    if (tmc_axis_read_sg(hw, &sg, &flag) != AXIS_HW_OK) {
        return SEEK_ERROR;
    }
    const int32_t since_cruise = a->cruising ? (int32_t)elapsed_ms(now_ms, a->t_cruise) : -1;
    const stall_source_t src = stall_det_update(&a->sd, since_cruise, sg, flag);
    if (a->sd.baseline_valid && !a->thr_checked) {
        /* Let the chip comparator use the calibrated threshold as well. */
        const uint8_t thr = stall_det_hw_threshold(&a->sd);
        a->thr_checked = true;
        if (thr > a->cfg.tmc.sg4_thrs_home) {
            if (tmc_axis_set_sg_threshold(hw, thr) != AXIS_HW_OK) {
                return SEEK_ERROR;
            }
            a->thr_raised = true;
        }
    }
    return (src != STALL_NONE) ? SEEK_STALL : SEEK_RUN;
}

static void retract_begin(uint8_t hw, int8_t away, uint32_t now_ms, home_state_t next)
{
    board_axis_t *a = &g_axes[hw];
    if (estop_any()) {
        home_fail(hw);
        return;
    }
    const int32_t pos = stepgen_position(hw);
    const board_enc_t *e = enc_for_hw(hw);
    a->retract_pos = pos;
    a->retract_enc_ok = (e != NULL) && enc_fresh(e, now_ms);
    a->retract_counts = a->retract_enc_ok ? e->total_counts : 0;
    a->retract_epoch = a->retract_enc_ok ? e->epoch : 0U;
    stepgen_set_limits(hw, INT32_MIN, INT32_MAX);
    (void)stepgen_take_limit_hit(hw);
    stepgen_move_to(hw, sat_add(pos, (int32_t)away * mm_to_steps(a, a->cfg.home_retract_mm)),
                    a->cfg.home_speed_mm_s * a->cfg.steps_per_mm,
                    a->cfg.home_accel_mm_s2 * a->cfg.steps_per_mm);
    home_enter(a, next, now_ms);
}

/* Encoder sign/ratio from the last retract; arms the step-loss watchdog. */
static void calibrate_encoder(uint8_t hw, int32_t new_pos, uint32_t now_ms)
{
    board_axis_t *a = &g_axes[hw];
    const board_enc_t *e = enc_for_hw(hw);
    a->enc_cal = false;
    if ((e == NULL) || !a->retract_enc_ok || !enc_fresh(e, now_ms)
        || (e->epoch != a->retract_epoch)) {
        return;
    }
    const int32_t ds = stepgen_position(hw) - a->retract_pos;
    if (ds == 0) {
        return;
    }
    const float ratio = (float)(e->total_counts - a->retract_counts) / (float)ds;
    if (fabsf(fabsf(ratio) - ENC_COUNTS_PER_STEP) > (ENC_RATIO_TOL * ENC_COUNTS_PER_STEP)) {
        return; /* magnet/bus disagrees with the steps: run open loop */
    }
    a->enc_sign = (ratio > 0.0f) ? (int8_t)1 : (int8_t)-1;
    a->ref_pos = new_pos;
    a->ref_counts = e->total_counts;
    a->cal_epoch = e->epoch;
    a->follow_hits = 0U;
    a->enc_cal = true;
}

/* Establish the machine frame (0 = home/MIN end) and the travel limits. */
static void home_finish(uint8_t hw, uint32_t now_ms)
{
    board_axis_t *a = &g_axes[hw];
    int32_t travel = a->span_steps;
    if (a->two_end) {
        travel = a->p_max - a->p_min;
        const int32_t dev = travel - a->span_steps;
        if ((dev > a->span_tol_steps) || (dev < -a->span_tol_steps)) {
            home_fail(hw); /* measured span disagrees with the mechanics */
            return;
        }
    }
    const int32_t new_pos = stepgen_position(hw) - a->p_min;
    if ((travel <= 0) || !stepgen_set_position(hw, new_pos) || !restore_static_threshold(hw)
        || (tmc_axis_apply_profile(hw, AXIS_PROFILE_RUN, &a->cfg) != AXIS_HW_OK)) {
        home_fail(hw);
        return;
    }
    a->travel_steps = travel;
    stepgen_set_limits(hw, 0, travel);
    (void)stepgen_take_limit_hit(hw);
    calibrate_encoder(hw, new_pos, now_ms);
    a->homed = true;
    home_enter(a, HOME_IDLE, now_ms);
}

static xz_err_t home_start(uint8_t hw, uint32_t now_ms)
{
    board_axis_t *a = &g_axes[hw];
    if (!driver_configured(hw) || estop_any() || (a->home != HOME_IDLE) || stepgen_busy(hw)) {
        return XZ_ERR_STATE;
    }
    a->homed = false;
    a->enc_cal = false;
    a->fault_latched = false;
    a->thr_raised = false;
    if (tmc_axis_apply_profile(hw, AXIS_PROFILE_HOMING, &a->cfg) != AXIS_HW_OK) {
        return XZ_ERR_HW;
    }
    stepgen_set_vmin(hw, a->cfg.vmin_steps_s);
    stepgen_set_limits(hw, INT32_MIN, INT32_MAX);
    (void)stepgen_take_limit_hit(hw);
    driver_enable(hw, true);
    if (!a->enabled) {
        return XZ_ERR_STATE;
    }
    home_enter(a, HOME_PREP, now_ms);
    return XZ_OK;
}

static void home_step(uint8_t hw, uint32_t now_ms)
{
    board_axis_t *a = &g_axes[hw];
    seek_result_t r = SEEK_RUN;
    if ((a->home != HOME_IDLE) && estop_any()) {
        home_fail(hw);
        return;
    }
    switch (a->home) {
    case HOME_IDLE:
        break;
    case HOME_PREP:
        if (elapsed_ms(now_ms, a->t_state) >= (uint32_t)a->cfg.home_prep_ms) {
            if (a->cfg.home_backoff_mm > 0.0f) {
                /* Leave the home end first so the MIN seek gets a free run. */
                seek_arm(a, now_ms);
                stepgen_move_to(hw, sat_add(stepgen_position(hw),
                                            mm_to_steps(a, a->cfg.home_backoff_mm)),
                                a->cfg.home_speed_mm_s * a->cfg.steps_per_mm,
                                a->cfg.home_accel_mm_s2 * a->cfg.steps_per_mm);
                home_enter(a, HOME_BACKOFF, now_ms);
            } else if (seek_begin(hw, -1, now_ms)) {
                home_enter(a, HOME_SEEK_MIN, now_ms);
            } else {
                home_fail(hw);
            }
        }
        break;
    case HOME_BACKOFF:
        r = seek_poll(hw, now_ms);
        if ((r == SEEK_ENDED) || (r == SEEK_STALL)) {
            stepgen_halt(hw); /* a stall here means the carriage sat at the far end */
            if (seek_begin(hw, -1, now_ms)) {
                home_enter(a, HOME_SEEK_MIN, now_ms);
            } else {
                home_fail(hw);
            }
        } else if (r != SEEK_RUN) {
            home_fail(hw);
        } else {
            /* backing off */
        }
        break;
    case HOME_SEEK_MIN:
    case HOME_SEEK_MAX:
        r = seek_poll(hw, now_ms);
        if (r == SEEK_STALL) {
            stepgen_halt(hw);
            home_enter(a, (a->home == HOME_SEEK_MIN) ? HOME_SETTLE_MIN : HOME_SETTLE_MAX,
                       now_ms);
        } else if (r != SEEK_RUN) {
            home_fail(hw); /* no stall within the travel limit, timeout or SPI error */
        } else {
            /* seeking */
        }
        break;
    case HOME_SETTLE_MIN:
        if (elapsed_ms(now_ms, a->t_state) >= (uint32_t)a->cfg.home_settle_ms) {
            a->p_min = stepgen_position(hw);
            retract_begin(hw, 1, now_ms, HOME_RETRACT_MIN);
        }
        break;
    case HOME_SETTLE_MAX:
        if (elapsed_ms(now_ms, a->t_state) >= (uint32_t)a->cfg.home_settle_ms) {
            a->p_max = stepgen_position(hw);
            if ((a->p_max - a->p_min) < mm_to_steps(a, a->cfg.min_travel_mm)) {
                home_fail(hw); /* false stall */
            } else {
                retract_begin(hw, -1, now_ms, HOME_RETRACT_MAX);
            }
        }
        break;
    case HOME_RETRACT_MIN:
    case HOME_RETRACT_MAX:
        if (stepgen_take_limit_hit(hw)) {
            home_fail(hw);
        } else if (!stepgen_busy(hw)) {
            if ((a->home == HOME_RETRACT_MIN) && a->two_end) {
                if (seek_begin(hw, 1, now_ms)) {
                    home_enter(a, HOME_SEEK_MAX, now_ms);
                } else {
                    home_fail(hw);
                }
            } else {
                home_enter(a, HOME_REF_SETTLE, now_ms);
            }
        } else {
            /* retracting */
        }
        break;
    case HOME_REF_SETTLE:
        if (elapsed_ms(now_ms, a->t_state) >= XZ_BOARD_REF_SETTLE_MS) {
            home_finish(hw, now_ms);
        }
        break;
    default:
        home_fail(hw);
        break;
    }
}

/* ---- USART2 transport --------------------------------------------------------- */

static void uart_start(void)
{
    USART2->ICR = UART_ERROR_CLEAR;
    const uint32_t primask = irq_save();
    USART2->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
    irq_restore(primask);
}

static bool uart_tx_enqueue(const uint8_t *frame, size_t len)
{
    const uint32_t tail = g_uart_tx_tail;
    if (((uint32_t)(tail - g_uart_tx_head) >= UART_TX_SLOTS) || (len == 0U)
        || (len > XZ_REPLY_MAX_LEN)) {
        return false;
    }
    const uint32_t slot = tail & (UART_TX_SLOTS - 1U);
    (void)memcpy(g_uart_tx_slot[slot], frame, len);
    g_uart_tx_len[slot] = (uint16_t)len;
    __DMB(); /* slot contents before publication */
    g_uart_tx_tail = tail + 1U;
    const uint32_t primask = irq_save();
    USART2->CR1 |= USART_CR1_TXEIE_TXFNFIE;
    irq_restore(primask);
    return true;
}

static uint8_t uart_tx_depth(void)
{
    return (uint8_t)(uint32_t)(g_uart_tx_tail - g_uart_tx_head);
}

static void uart_isr(void)
{
    const uint32_t isr = USART2->ISR;
    if ((isr & UART_ERROR_FLAGS) != 0U) {
        if ((isr & USART_ISR_ORE) != 0U) {
            g_uart_overruns = g_uart_overruns + 1U;
        }
        USART2->ICR = UART_ERROR_CLEAR;
    }
    if ((isr & USART_ISR_RXNE_RXFNE) != 0U) {
        const uint8_t byte = (uint8_t)(USART2->RDR & 0xFFU);
        const uint32_t head = g_uart_rx_head;
        if ((uint32_t)(head - g_uart_rx_tail) < UART_RX_CAPACITY) {
            g_uart_rx_buf[head & (UART_RX_CAPACITY - 1U)] = byte;
            __DMB(); /* byte before head publication */
            g_uart_rx_head = head + 1U;
        } else {
            g_uart_rx_drops = g_uart_rx_drops + 1U;
        }
    }
    if (((USART2->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0U) && ((isr & USART_ISR_TXE_TXFNF) != 0U)) {
        const uint32_t head = g_uart_tx_head;
        if (head != g_uart_tx_tail) {
            __DMB(); /* observe slot contents published with tail */
            const uint32_t slot = head & (UART_TX_SLOTS - 1U);
            USART2->TDR = (uint32_t)g_uart_tx_slot[slot][g_uart_tx_pos];
            ++g_uart_tx_pos;
            if (g_uart_tx_pos >= (uint32_t)g_uart_tx_len[slot]) {
                g_uart_tx_pos = 0U;
                g_uart_tx_head = head + 1U;
            }
        } else {
            USART2->CR1 &= ~(uint32_t)USART_CR1_TXEIE_TXFNFIE;
        }
    }
    __DSB();
}

/* ---- SEGGER RTT Ch 0 NDJSON telemetry (probe-agnostic, main loop only) -------- */

static const char *rtt_state_name(xz_state_t st)
{
    switch (st) {
    case XZ_STATE_BOOT:            return "BOOT";
    case XZ_STATE_UNHOMED:         return "UNHOMED";
    case XZ_STATE_HOMING_Z:        return "HOMING_Z";
    case XZ_STATE_HOMING_X:        return "HOMING_X";
    case XZ_STATE_READY:           return "READY";
    case XZ_STATE_WAIT_PLC:        return "WAIT_PLC";
    case XZ_STATE_MOVE_X_PICK:     return "MOVE_X_PICK";
    case XZ_STATE_MOVE_Z_PICK_DOWN:return "MOVE_Z_PICK_DOWN";
    case XZ_STATE_VACUUM_GRIP:     return "VACUUM_GRIP";
    case XZ_STATE_MOVE_Z_PICK_UP:  return "MOVE_Z_PICK_UP";
    case XZ_STATE_ROTATE_R:        return "ROTATE_R";
    case XZ_STATE_MOVE_X_PLACE:    return "MOVE_X_PLACE";
    case XZ_STATE_MOVE_Z_PLACE_DOWN:return "MOVE_Z_PLACE_DOWN";
    case XZ_STATE_VACUUM_RELEASE:  return "VACUUM_RELEASE";
    case XZ_STATE_MOVE_Z_PLACE_UP: return "MOVE_Z_PLACE_UP";
    case XZ_STATE_RETURN_STANDBY:  return "RETURN_STANDBY";
    case XZ_STATE_FAULT:           return "FAULT";
    case XZ_STATE_ESTOP:           return "ESTOP";
    default:                       return "UNKNOWN";
    }
}

static void rtt_emit(int len)
{
    if ((len <= 0) || ((size_t)len >= sizeof(g_rtt_line))) {
        ++g_rtt_drops;
        return;
    }
    if (SEGGER_RTT_Write(0U, g_rtt_line, (unsigned int)len) < (unsigned int)len) {
        ++g_rtt_drops;
    }
}

static void rtt_log_cmd(uint32_t now_ms, const char *src, const xz_cmd_t *cmd)
{
    const int n = snprintf(
        g_rtt_line, sizeof(g_rtt_line),
        "{\"t\":%" PRIu32 ",\"ev\":\"cmd\",\"src\":\"%s\",\"type\":%u,"
        "\"obj\":%u,\"cls\":%u,\"x\":%" PRId16 ",\"y\":%" PRId16 ","
        "\"ang\":%u,\"corr\":%" PRId16 "}\n",
        now_ms, src, (unsigned int)cmd->command_type, (unsigned int)cmd->obj_id,
        (unsigned int)cmd->class_id, cmd->x_01mm, cmd->y_01mm,
        (unsigned int)cmd->angle_01deg, cmd->corr_01deg);
    rtt_emit(n);
}

static void rtt_log_rx_err(uint32_t now_ms, const char *src, const char *kind,
                           const xz_proto_parser_t *p)
{
    const int n = snprintf(
        g_rtt_line, sizeof(g_rtt_line),
        "{\"t\":%" PRIu32 ",\"ev\":\"rx_err\",\"src\":\"%s\",\"kind\":\"%s\","
        "\"crc_n\":%" PRIu32 ",\"fmt_n\":%" PRIu32 "}\n",
        now_ms, src, kind, p->crc_errors, p->format_errors);
    rtt_emit(n);
}

static void rtt_log_reply(uint32_t now_ms, uint8_t rec_type, size_t len, bool queued)
{
    const int n = snprintf(
        g_rtt_line, sizeof(g_rtt_line),
        "{\"t\":%" PRIu32 ",\"ev\":\"reply\",\"rec\":%u,\"len\":%u,"
        "\"ok\":%u,\"seq\":%" PRIu32 ",\"st\":\"%s\",\"faults\":%" PRIu32 "}\n",
        now_ms, (unsigned int)rec_type, (unsigned int)len, queued ? 1U : 0U,
        g_seq.record_seq, rtt_state_name(g_seq.state), g_seq.faults);
    rtt_emit(n);
}

/* ---- Host command intake ------------------------------------------------------- */

static void feed_byte(xz_proto_parser_t *p, const char *src, uint8_t byte, uint32_t now_ms)
{
    xz_cmd_t cmd = {0};
    switch (xz_proto_parser_feed(p, byte, now_ms, &cmd)) {
    case XZ_PROTO_FRAME_OK:
        rtt_log_cmd(now_ms, src, &cmd);
        xz_seq_submit(&g_seq, &cmd, now_ms);
        break;
    case XZ_PROTO_CRC_ERR:
        rtt_log_rx_err(now_ms, src, "crc", p);
        break;
    case XZ_PROTO_FORMAT_ERR:
        rtt_log_rx_err(now_ms, src, "fmt", p);
        break;
    case XZ_PROTO_NONE:
    default:
        break;
    }
}

static void comms_service(uint32_t now_ms)
{
    if (g_usb_ok) {
        usb_cdc_port_poll();
        uint8_t buf[USB_RX_CHUNK];
        for (uint32_t chunk = 0U; chunk < USB_RX_CHUNKS_PER_POLL; ++chunk) {
            const uint32_t n = usb_cdc_port_read(buf, USB_RX_CHUNK);
            for (uint32_t i = 0U; i < n; ++i) {
                feed_byte(&g_parser_usb, "usb", buf[i], now_ms);
            }
            if (n < USB_RX_CHUNK) {
                break;
            }
        }
    }
    /* At most one ring's worth per poll keeps the loop bounded. */
    for (uint32_t i = 0U; i < UART_RX_CAPACITY; ++i) {
        const uint32_t tail = g_uart_rx_tail;
        if (tail == g_uart_rx_head) {
            break;
        }
        __DMB(); /* observe the byte published with head */
        const uint8_t byte = g_uart_rx_buf[tail & (UART_RX_CAPACITY - 1U)];
        __DMB(); /* byte consumed before the slot is released */
        g_uart_rx_tail = tail + 1U;
        feed_byte(&g_parser_uart, "uart", byte, now_ms);
    }
    xz_proto_parser_tick(&g_parser_usb, now_ms);
    xz_proto_parser_tick(&g_parser_uart, now_ms);
}

/* ---- xz_seq_ops_t bindings --------------------------------------------------- */

static xz_err_t op_start_home_z(void *ctx)
{
    (void)ctx;
    const uint32_t now_ms = HAL_GetTick();
    const xz_err_t err = home_start(HW_Z, now_ms);
    if ((err == XZ_OK) && driver_configured(HW_R) && !g_axes[HW_R].enabled) {
        /* R holds the nozzle orientation from the start of every HOME. */
        stepgen_reset_axis(HW_R);
        driver_enable(HW_R, true);
    }
    return err;
}

static xz_err_t op_start_home_x(void *ctx)
{
    (void)ctx;
    return home_start(HW_X, HAL_GetTick());
}

static xz_err_t move_linear(uint8_t hw, int32_t target_steps)
{
    const board_axis_t *a = &g_axes[hw];
    if (!a->homed || !a->enabled || (a->home != HOME_IDLE) || !driver_configured(hw)
        || estop_any()) {
        return XZ_ERR_STATE;
    }
    if ((target_steps < 0) || (target_steps > a->travel_steps)) {
        return XZ_ERR_RANGE;
    }
    stepgen_move_to(hw, target_steps, a->run_speed, a->run_accel);
    return XZ_OK;
}

static xz_err_t op_move_x(void *ctx, int32_t target_steps)
{
    (void)ctx;
    return move_linear(HW_X, target_steps);
}

static xz_err_t op_move_z(void *ctx, int32_t target_steps)
{
    (void)ctx;
    return move_linear(HW_Z, target_steps);
}

static xz_err_t op_move_r(void *ctx, int32_t delta_steps)
{
    (void)ctx;
    const board_axis_t *r = &g_axes[HW_R];
    if (!r->enabled || !driver_configured(HW_R) || stepgen_busy(HW_R)) {
        return XZ_ERR_STATE;
    }
    const int64_t target = (int64_t)stepgen_position(HW_R) + (int64_t)delta_steps;
    if ((target > (int64_t)INT32_MAX) || (target < (int64_t)INT32_MIN)) {
        return XZ_ERR_OVERFLOW;
    }
    stepgen_move_to(HW_R, (int32_t)target, r->run_speed, r->run_accel);
    return XZ_OK;
}

static bool op_axis_busy(void *ctx, xz_axis_t axis)
{
    (void)ctx;
    uint8_t hw = 0U;
    if (!hw_index(axis, &hw)) {
        return false;
    }
    return (g_axes[hw].home != HOME_IDLE) || stepgen_busy(hw);
}

static bool op_axis_fault(void *ctx, xz_axis_t axis)
{
    (void)ctx;
    uint8_t hw = 0U;
    if (!hw_index(axis, &hw)) {
        return true;
    }
    return !driver_configured(hw) || g_axes[hw].fault_latched;
}

static void op_abort_all_axes(void *ctx)
{
    (void)ctx;
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        stepgen_halt(hw);
    }
    safe_levels_bsrr(); /* ENN HIGH first, then STEP LOW */
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        board_axis_t *a = &g_axes[hw];
        stepgen_reset_axis(hw); /* resync the STEP edge level; frame is now invalid */
        a->enabled = false;
        a->homed = false;
        a->enc_cal = false;
        a->follow_hits = 0U;
        a->home = HOME_IDLE;
        /* Latched board faults are handed over to the sequencer's own latch. */
        a->fault_latched = false;
    }
}

static void op_set_vacuum(void *ctx, bool on)
{
    (void)ctx;
    const uint32_t primask = irq_save();
    pin_write(XZ_VACUUM_GPIO_Port, XZ_VACUUM_Pin, on && !estop_any());
    irq_restore(primask);
}

static void op_set_plc_ready(void *ctx, bool ready)
{
    (void)ctx;
    const uint32_t primask = irq_save();
    pin_write(XZ_PLC_READY_GPIO_Port, XZ_PLC_READY_Pin, ready && !estop_any());
    irq_restore(primask);
}

static bool op_emit_reply(void *ctx, const uint8_t *frame, size_t len)
{
    (void)ctx;
    if ((frame == NULL) || (len == 0U) || (len > XZ_REPLY_MAX_LEN)) {
        return false;
    }
    bool queued = uart_tx_enqueue(frame, len);
    if (g_usb_ok && usb_cdc_port_is_mounted()) {
        queued = usb_cdc_port_write_all(frame, (uint32_t)len, XZ_BOARD_USB_TX_TIMEOUT_MS)
            || queued;
    }
    rtt_log_reply(HAL_GetTick(), (len > 3U) ? frame[3] : 0U, len, queued);
    return queued;
}

static uint16_t age_ms_u16(bool seen, uint32_t now_ms, uint32_t since_ms)
{
    if (!seen) {
        return UINT16_MAX;
    }
    const uint32_t age = elapsed_ms(now_ms, since_ms);
    return (age > (uint32_t)UINT16_MAX) ? UINT16_MAX : (uint16_t)age;
}

static uint32_t drv_status_of(uint8_t hw)
{
    const tmc_axis_info_t *info = tmc_axis_info(hw);
    return (info != NULL) ? info->drv_status : 0U;
}

static void op_fill_status_hw(void *ctx, xz_diag_status_t *status)
{
    (void)ctx;
    const uint32_t now_ms = HAL_GetTick();
    enc_snapshot_t sx;
    enc_snapshot_t sz;
    encoder_snapshot(&g_enc[XZ_AXIS_X], &g_axes[HW_X], &sx);
    encoder_snapshot(&g_enc[XZ_AXIS_Z], &g_axes[HW_Z], &sz);

    status->tx_queue_depth = uart_tx_depth();
    status->rx_crc_errors = g_parser_usb.crc_errors + g_parser_uart.crc_errors;
    status->rx_format_errors = g_parser_usb.format_errors + g_parser_uart.format_errors;
    status->rx_overflows = g_uart_overruns + g_uart_rx_drops;
    status->x_drv_status = drv_status_of(HW_X);
    status->z_drv_status = drv_status_of(HW_Z);
    status->x_position_steps = stepgen_position(HW_X);
    status->z_position_steps = stepgen_position(HW_Z);
    status->x_unwrap_counts = (int32_t)sx.total_counts;
    status->z_unwrap_counts = (int32_t)sz.total_counts;
    status->x_max_sample_gap_us = sx.max_gap_us;
    status->z_max_sample_gap_us = sz.max_gap_us;
    status->x_as_status = sx.status;
    status->z_as_status = sz.status;
    status->x_agc = sx.agc;
    status->z_agc = sz.agc;
    status->x_home_offset_counts = (int32_t)sx.ref_counts;
    status->z_home_offset_counts = (int32_t)sz.ref_counts;
    status->x_health_age_ms = age_ms_u16(sx.health_seen, now_ms, sx.health_ms);
    status->z_health_age_ms = age_ms_u16(sz.health_seen, now_ms, sz.health_ms);
}

static void rtt_log_boot(uint32_t now_ms)
{
    const int n = snprintf(
        g_rtt_line, sizeof(g_rtt_line),
        "{\"t\":%" PRIu32 ",\"ev\":\"boot\",\"usb\":%u,\"cfg_ok\":%u,"
        "\"dry\":%u,\"bounds\":%u,\"x_drv\":%u,\"z_drv\":%u,\"r_drv\":%u}\n",
        now_ms, g_usb_ok ? 1U : 0U, g_seq.config_ok ? 1U : 0U,
        g_cfg.dry_run ? 1U : 0U, g_cfg.bounds_confirmed ? 1U : 0U,
        driver_configured(HW_X) ? 1U : 0U, driver_configured(HW_Z) ? 1U : 0U,
        driver_configured(HW_R) ? 1U : 0U);
    rtt_emit(n);
}

static void rtt_log_state(uint32_t now_ms, xz_state_t from, xz_state_t to,
                          bool estop, bool plc, bool vac)
{
    const int n = snprintf(
        g_rtt_line, sizeof(g_rtt_line),
        "{\"t\":%" PRIu32 ",\"ev\":\"state\",\"from\":\"%s\",\"to\":\"%s\","
        "\"faults\":%" PRIu32 ",\"homed\":%u,\"estop\":%u,\"plc\":%u,\"vac\":%u}\n",
        now_ms, rtt_state_name(from), rtt_state_name(to), g_seq.faults,
        (unsigned int)g_seq.homed_mask, estop ? 1U : 0U, plc ? 1U : 0U,
        vac ? 1U : 0U);
    rtt_emit(n);
}

static void rtt_log_stat(uint32_t now_ms)
{
    enc_snapshot_t sx;
    enc_snapshot_t sz;
    encoder_snapshot(&g_enc[XZ_AXIS_X], &g_axes[HW_X], &sx);
    encoder_snapshot(&g_enc[XZ_AXIS_Z], &g_axes[HW_Z], &sz);
    const uint32_t rx_ok = g_parser_usb.frames_ok + g_parser_uart.frames_ok;
    const uint32_t rx_err = g_parser_usb.crc_errors + g_parser_uart.crc_errors
        + g_parser_usb.format_errors + g_parser_uart.format_errors;
    const int n = snprintf(
        g_rtt_line, sizeof(g_rtt_line),
        "{\"t\":%" PRIu32 ",\"ev\":\"stat\",\"st\":\"%s\",\"faults\":%" PRIu32 ","
        "\"homed\":%u,\"x_st\":%" PRId32 ",\"z_st\":%" PRId32 ","
        "\"x_enc\":%" PRId32 ",\"z_enc\":%" PRId32 ",\"x_agc\":%u,\"z_agc\":%u,"
        "\"x_drv\":%" PRIu32 ",\"z_drv\":%" PRIu32 ",\"usb_up\":%u,"
        "\"rx_ok\":%" PRIu32 ",\"rx_err\":%" PRIu32 ",\"rej\":%" PRIu32 ","
        "\"drops\":%" PRIu32 ",\"rtt_drops\":%" PRIu32 "}\n",
        now_ms, rtt_state_name(g_seq.state), g_seq.faults,
        (unsigned int)g_seq.homed_mask, stepgen_position(HW_X),
        stepgen_position(HW_Z), (int32_t)sx.total_counts,
        (int32_t)sz.total_counts, (unsigned int)sx.agc, (unsigned int)sz.agc,
        drv_status_of(HW_X), drv_status_of(HW_Z),
        (g_usb_ok && usb_cdc_port_is_mounted()) ? 1U : 0U, rx_ok, rx_err,
        g_seq.rejected_commands, g_seq.tx_record_drops, g_rtt_drops);
    rtt_emit(n);
}

static void rtt_service(uint32_t now_ms)
{
    const bool plc = xz_plc_in_level(&g_plc);
    const bool vac = xz_vacuum_output(&g_seq.vacuum);
    const bool estop = g_seq.estop_input;
    if ((g_seq.state != g_rtt_last_state) || (g_seq.faults != g_rtt_last_faults)
        || (plc != g_rtt_last_plc) || (vac != g_rtt_last_vac)
        || (estop != g_rtt_last_estop)) {
        rtt_log_state(now_ms, g_rtt_last_state, g_seq.state, estop, plc, vac);
        g_rtt_last_state = g_seq.state;
        g_rtt_last_faults = g_seq.faults;
        g_rtt_last_plc = plc;
        g_rtt_last_vac = vac;
        g_rtt_last_estop = estop;
    }
#if XZ_BOARD_RTT_STAT_MS > 0U
    if (elapsed_ms(now_ms, g_t_rtt_stat_ms) >= XZ_BOARD_RTT_STAT_MS) {
        g_t_rtt_stat_ms = now_ms;
        rtt_log_stat(now_ms);
    }
#endif
}

static const xz_seq_ops_t k_seq_ops = {
    .ctx = NULL,
    .start_home_z = op_start_home_z,
    .start_home_x = op_start_home_x,
    .move_x = op_move_x,
    .move_z = op_move_z,
    .move_r = op_move_r,
    .axis_busy = op_axis_busy,
    .axis_fault = op_axis_fault,
    .abort_all_axes = op_abort_all_axes,
    .set_vacuum = op_set_vacuum,
    .set_plc_ready = op_set_plc_ready,
    .emit_reply = op_emit_reply,
    .fill_status_hw = op_fill_status_hw,
};

/* ---- Status LED ----------------------------------------------------------------- */

static void led_update(uint32_t now_ms)
{
    bool on = false;
    const xz_state_t st = xz_seq_state(&g_seq);
    switch (st) {
    case XZ_STATE_READY:
        on = (now_ms % LED_READY_PERIOD_MS) < (LED_READY_PERIOD_MS / 2U);
        break;
    case XZ_STATE_HOMING_Z:
    case XZ_STATE_HOMING_X:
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
        on = (now_ms % LED_ACTIVE_PERIOD_MS) < (LED_ACTIVE_PERIOD_MS / 2U);
        break;
    case XZ_STATE_BOOT:
    case XZ_STATE_UNHOMED:
        on = (now_ms % LED_IDLE_PERIOD_MS) < LED_IDLE_ON_MS;
        break;
    case XZ_STATE_FAULT:
    case XZ_STATE_ESTOP:
    default:
        on = (now_ms % LED_FAULT_PERIOD_MS) < (LED_FAULT_PERIOD_MS / 2U);
        break;
    }
    pin_write(LD2_GPIO_Port, LD2_Pin, on);
}

/* ---- IWDG1 ---------------------------------------------------------------------- */

static bool iwdg1_start(void)
{
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1; /* freeze while halted by a debugger */
    IWDG1->KR = IWDG_KEY_START;
    IWDG1->KR = IWDG_KEY_UNLOCK;
    IWDG1->PR = IWDG_PR_DIV32;
    IWDG1->RLR = IWDG_RELOAD_1S;
    const uint32_t start_ms = HAL_GetTick();
    while ((IWDG1->SR & IWDG_SR_BUSY) != 0U) {
        if (elapsed_ms(HAL_GetTick(), start_ms) >= IWDG_SR_TIMEOUT_MS) {
            return false;
        }
    }
    IWDG1->KR = IWDG_KEY_RELOAD;
    return true;
}

static void dwt_start(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U; /* unlock the Cortex-M7 DWT for standalone runs */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t per_us = SystemCoreClock / US_PER_S;
    g_cycles_per_us = (per_us > 0U) ? per_us : 1U;
}

/* ---- Main-loop periodic services ------------------------------------------------ */

static void axes_service(uint32_t now_ms)
{
    if (estop_any()) {
        /* Never advance homing or re-arm step generation after an E-Stop: the
         * sequencer (fed from tick_service) latches the fault and aborts the axes. */
        return;
    }
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        board_axis_t *a = &g_axes[hw];
        if (a->home != HOME_IDLE) {
            if (driver_configured(hw)) {
                home_step(hw, now_ms);
            } else {
                home_fail(hw);
            }
        } else if (stepgen_take_limit_hit(hw)) {
            axis_stop_unsafe(hw); /* hard travel limit refused a step */
            a->fault_latched = true;
        } else {
            /* idle or positioning */
        }
    }
    if (elapsed_ms(now_ms, g_t_tmc_health_ms) >= XZ_BOARD_TMC_HEALTH_MS) {
        g_t_tmc_health_ms = now_ms;
        tmc_health_poll();
    }
    if (elapsed_ms(now_ms, g_t_tmc_probe_ms) >= XZ_BOARD_TMC_PROBE_MS) {
        g_t_tmc_probe_ms = now_ms;
        tmc_probe();
    }
}

static void tick_service(uint32_t now_ms)
{
    const bool plc_raw = pin_read(XZ_PLC_IN_GPIO_Port, XZ_PLC_IN_Pin);
#if XZ_PLC_IN_ACTIVE_HIGH
    xz_plc_in_sample(&g_plc, plc_raw, now_ms);
#else
    xz_plc_in_sample(&g_plc, !plc_raw, now_ms);
#endif
    xz_wdg_report(&g_wdg, XZ_WDG_BIT_PLC);

    if (elapsed_ms(now_ms, g_t_enc_ms) >= XZ_BOARD_ENC_PERIOD_MS) {
        g_t_enc_ms = now_ms;
        encoder_service(now_ms);
    }
    if (elapsed_ms(now_ms, g_t_enc_health_ms) >= XZ_BOARD_ENC_HEALTH_MS) {
        g_t_enc_health_ms = now_ms;
        encoder_health_poll(now_ms);
    }
    xz_wdg_report(&g_wdg, XZ_WDG_BIT_ENCODER);

    axes_service(now_ms);

    bool estop = estop_pin_active();
    if (g_estop_latched) {
        estop = true;
        g_estop_latched = false; /* the sequencer latches ESTOP from here on */
    }
    xz_seq_step(&g_seq, now_ms, estop);
    xz_wdg_report(&g_wdg, XZ_WDG_BIT_SEQ);

    led_update(now_ms);
    rtt_service(now_ms);
}

/* ---- Interrupt callbacks ---------------------------------------------------------- */

static as5600_stm32_hal_t *port_for_i2c(const I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) {
        return &g_enc[XZ_AXIS_X].port;
    }
    if (hi2c == &hi2c4) {
        return &g_enc[XZ_AXIS_Z].port;
    }
    return NULL;
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    as5600_stm32_hal_on_rx_complete(port_for_i2c(hi2c));
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    as5600_stm32_hal_on_rx_complete(port_for_i2c(hi2c));
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    as5600_stm32_hal_on_error(port_for_i2c(hi2c));
}

void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *hi2c)
{
    as5600_stm32_hal_on_error(port_for_i2c(hi2c));
}

/* PG15 (B1 / STOP7) falling edge: E-Stop. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != B1_Pin) {
        return;
    }
    g_estop_latched = true;
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        stepgen_halt(hw);
    }
    safe_levels_bsrr();
}

/* ---- fw_app.h entry points ----------------------------------------------------- */

void fw_app_init(void)
{
    force_safe_outputs();

    __HAL_RCC_TIM23_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM2_IRQn, XZ_BOARD_IRQ_PRIO_TIM2, 0U);
    HAL_NVIC_SetPriority(TIM5_IRQn, XZ_BOARD_IRQ_PRIO_TIM5, 0U);
    HAL_NVIC_SetPriority(TIM23_IRQn, XZ_BOARD_IRQ_PRIO_TIM23, 0U);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_NVIC_EnableIRQ(TIM5_IRQn);
    HAL_NVIC_EnableIRQ(TIM23_IRQn);
    HAL_NVIC_SetPriority(B1_EXTI_IRQn, XZ_BOARD_IRQ_PRIO_ESTOP, 0U);
    HAL_NVIC_EnableIRQ(B1_EXTI_IRQn);
    dwt_start();
    SEGGER_RTT_Init();
    _SEGGER_RTT.aUp[0].Flags = SEGGER_RTT_MODE_NO_BLOCK_SKIP;

    init_axes();
    for (uint8_t hw = 0U; hw < HW_COUNT; ++hw) {
        stepgen_reset_axis(hw);
    }

    static const TMC2240_SPIConfig_t spi_cfgs[HW_COUNT] = {
        [HW_Z] = {&hspi1, TMC_CS0_GPIO_Port, TMC_CS0_Pin, TMC_SPI_TIMEOUT_MS},
        [HW_X] = {&hspi1, TMC_CS1_GPIO_Port, TMC_CS1_Pin, TMC_SPI_TIMEOUT_MS},
        [HW_R] = {&hspi1, TMC_CS2_GPIO_Port, TMC_CS2_Pin, TMC_SPI_TIMEOUT_MS},
    };
    if (tmc_axis_bus_init(spi_cfgs, (uint8_t)HW_COUNT)) {
        HAL_Delay(TMC_BUS_SETTLE_MS);
        tmc_probe();
    }
    encoders_init();

    const uint32_t now_ms = HAL_GetTick();
    if ((xz_config_set_defaults(&g_cfg) != XZ_OK)
        || (xz_proto_parser_init(&g_parser_usb, g_cfg.frame_interbyte_timeout_ms) != XZ_OK)
        || (xz_proto_parser_init(&g_parser_uart, g_cfg.frame_interbyte_timeout_ms) != XZ_OK)
        || (xz_plc_in_init(&g_plc, g_cfg.plc_debounce_ms, g_cfg.plc_stuck_high_ms, now_ms)
            != XZ_OK)
        /* parser == NULL: fill_status_hw reports the merged USB + USART2 counters. */
        || (xz_seq_init(&g_seq, &g_cfg, &k_seq_ops, &g_plc, NULL, now_ms) != XZ_OK)) {
        Error_Handler();
    }

    g_usb_ok = usb_cdc_port_init();
    uart_start();

    if (!iwdg1_start()
        || (xz_wdg_init(&g_wdg, XZ_WDG_ALL_MASK, XZ_BOARD_WDG_DEADLINE_MS, HAL_GetTick())
            != XZ_OK)) {
        Error_Handler();
    }
    g_last_tick_ms = HAL_GetTick();
    g_t_enc_ms = g_last_tick_ms;
    g_t_enc_health_ms = g_last_tick_ms;
    g_t_tmc_health_ms = g_last_tick_ms;
    g_t_tmc_probe_ms = g_last_tick_ms;
    g_t_rtt_stat_ms = g_last_tick_ms;
    g_rtt_last_state = g_seq.state;
    g_rtt_last_faults = g_seq.faults;
    g_rtt_last_plc = xz_plc_in_level(&g_plc);
    g_rtt_last_vac = xz_vacuum_output(&g_seq.vacuum);
    g_rtt_last_estop = g_seq.estop_input;
    g_rtt_drops = 0U;
    g_initialized = true;
    rtt_log_boot(g_last_tick_ms);
    xz_seq_emit_status(&g_seq, g_last_tick_ms); /* unsolicited boot record */
}

void fw_app_poll(void)
{
    if (!g_initialized) {
        return;
    }
    const uint32_t now_ms = HAL_GetTick();
    comms_service(now_ms);
    xz_wdg_report(&g_wdg, XZ_WDG_BIT_COMMS);
    if (now_ms != g_last_tick_ms) {
        g_last_tick_ms = now_ms;
        tick_service(now_ms);
    }
    if (xz_wdg_should_kick(&g_wdg, HAL_GetTick())) {
        IWDG1->KR = IWDG_KEY_RELOAD;
    }
}

void fw_app_tim_irq(uint8_t motor)
{
    stepgen_irq_handler(motor);
    __DSB(); /* UIF clear lands before exception return */
}

bool fw_app_usart2_irq(void)
{
    uart_isr();
    return true;
}

void fw_app_error_handler(void)
{
    force_safe_outputs();
}
