/**
 * @file    encoder.c
 * @brief   Dual AS5600 magnetic encoder manager (see encoder.h).
 */
#include "encoder.h"

#include "app_config.h"
#include "as5600_lut_store.h"
#include "as5600_stm32_flash.h"
#include "as5600_stm32_hal.h"
#include "enc_track.h"
#include "stepgen.h"

#include <string.h>

#define ENC_READ_TIMEOUT_MS 5U
#define ENC_DIAG_TIMEOUT_MS 10U
#define ENC_PROBE_TIMEOUT_MS 2U
#define ENC_CONF_TIMEOUT_MS  20U
#define ENC_FRESH_MS         20U
#define ENC_ERROR_LIMIT      3U
#define ENC_RETRY_MS         1000U

typedef struct {
    I2C_HandleTypeDef *i2c;
    as5600_t           dev;
    as5600_stm32_hal_t port;
    enc_track_t        track;
    encoder_info_t     info;
    as5600_lut_t         lut;
    as5600_observer_t  obs;
    uint32_t           t_last_cyccnt;
    bool               has_cyccnt;
    uint32_t           t_retry;
} enc_t;

/* SCL/SDA pins of the encoder buses, used for the bus-clear sequence. They
 * must match the pin assignment in MotionFirmware.ioc / stm32h7xx_hal_msp.c. */
typedef struct {
    const I2C_TypeDef *inst;
    GPIO_TypeDef      *scl_port;
    uint16_t           scl_pin;
    GPIO_TypeDef      *sda_port;
    uint16_t           sda_pin;
} i2c_pins_t;

static const i2c_pins_t k_pins[] = {
    { I2C1, GPIOB, GPIO_PIN_8, GPIOB, GPIO_PIN_9 }, /* PB8 SCL, PB9 SDA (J73) */
    { I2C4, GPIOB, GPIO_PIN_6, GPIOB, GPIO_PIN_7 }, /* PB6 SCL, PB7 SDA (J43 BLTouch) */
};

static enc_t   g_enc[ENCODER_MAX];
static uint8_t g_enc_count;
static uint8_t g_diag_rr;

static as5600_stm32_hal_t *port_for_i2c(const I2C_HandleTypeDef *hi2c)
{
    uint8_t i;

    for (i = 0U; i < g_enc_count; i++) {
        if (g_enc[i].i2c == hi2c) {
            return &g_enc[i].port;
        }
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

static void dwt_enable(void)
{
    if (((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U) ||
        ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->LAR = 0xC5ACCE55U; /* Unlock Cortex-M7 DWT without debugger attached */
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

static void delay_us(uint32_t us)
{
    uint32_t t0;
    uint32_t ticks;
    uint32_t guard;

    dwt_enable();
    t0 = DWT->CYCCNT;
    ticks = us * (SystemCoreClock / 1000000U);
    guard = ticks + 1000U;
    while (((DWT->CYCCNT - t0) < ticks) && (guard > 0U)) {
        guard--;
    }
}

static const i2c_pins_t *find_pins(const I2C_TypeDef *inst)
{
    size_t i;

    for (i = 0U; i < sizeof(k_pins) / sizeof(k_pins[0]); i++) {
        if (k_pins[i].inst == inst) {
            return &k_pins[i];
        }
    }
    return NULL;
}

/* Release a slave that holds SDA low (e.g. after an MCU reset in the middle
 * of a read): clock SCL until SDA is free, send STOP, re-initialise I2C
 * (HAL_I2C_Init also pulses SWRST, clearing a stuck BUSY flag). */
static void bus_recover(I2C_HandleTypeDef *h)
{
    const i2c_pins_t *p = find_pins(h->Instance);
    GPIO_InitTypeDef g = { 0 };
    int i;

    if (p == NULL) {
        return;
    }
    (void)HAL_I2C_DeInit(h);
    HAL_GPIO_WritePin(p->scl_port, p->scl_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(p->sda_port, p->sda_pin, GPIO_PIN_SET);
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = p->scl_pin;
    HAL_GPIO_Init(p->scl_port, &g);
    g.Pin = p->sda_pin;
    HAL_GPIO_Init(p->sda_port, &g);
    delay_us(10U);
    for (i = 0; (i < 9) && (HAL_GPIO_ReadPin(p->sda_port, p->sda_pin) == GPIO_PIN_RESET); i++) {
        HAL_GPIO_WritePin(p->scl_port, p->scl_pin, GPIO_PIN_RESET);
        delay_us(5U);
        HAL_GPIO_WritePin(p->scl_port, p->scl_pin, GPIO_PIN_SET);
        delay_us(5U);
    }
    HAL_GPIO_WritePin(p->scl_port, p->scl_pin, GPIO_PIN_RESET);
    delay_us(5U);
    HAL_GPIO_WritePin(p->sda_port, p->sda_pin, GPIO_PIN_RESET);
    delay_us(5U);
    HAL_GPIO_WritePin(p->scl_port, p->scl_pin, GPIO_PIN_SET);
    delay_us(5U);
    HAL_GPIO_WritePin(p->sda_port, p->sda_pin, GPIO_PIN_SET); /* STOP */
    delay_us(5U);
    (void)HAL_I2C_Init(h);
}

static bool is_magnet_result(as5600_result_t r)
{
    return (r == AS5600_ERROR_NO_MAGNET) || (r == AS5600_ERROR_MAGNET_WEAK) ||
           (r == AS5600_ERROR_MAGNET_STRONG);
}

static as5600_result_t read_diag(enc_t *e)
{
    as5600_diagnostics_t d;
    as5600_result_t r = as5600_read_diagnostics(&e->dev, &d, ENC_DIAG_TIMEOUT_MS);

    if (r == AS5600_OK) {
        e->info.status = d.status;
        e->info.agc = d.agc;
        e->info.magnitude = d.magnitude;
        r = as5600_magnet_status(d.status);
    }
    return r;
}

static void mark_failed(enc_t *e, as5600_result_t r)
{
    e->info.last_result = r;
    if (e->info.healthy) {
        e->info.healthy = false;
        e->info.epoch++; /* multi-turn continuity lost */
    }
    as5600_observer_reset(&e->obs);
    e->has_cyccnt = false;
    e->info.vel_dps = 0.0f;
    e->t_retry = HAL_GetTick();
}

/* Bind the driver, program the volatile filter settings and check the magnet.
 * Tracking restarts from the absolute angle (new epoch). */
static void start(enc_t *e)
{
    as5600_config_t cfg;
    as5600_result_t r = as5600_stm32_hal_init(&e->dev, &e->port, e->i2c, NULL);

    e->info.bound = (r == AS5600_OK);
    if (!e->info.bound) {
        mark_failed(e, r);
        return;
    }
    {
        const HAL_StatusTypeDef ready = HAL_I2C_IsDeviceReady(
            e->i2c, (uint16_t)((uint32_t)AS5600_I2C_ADDRESS << 1U), 1U,
            ENC_PROBE_TIMEOUT_MS);
        if (ready != HAL_OK) {
            if (ready == HAL_BUSY) {
                r = AS5600_ERROR_BUSY;
            } else if ((ready == HAL_TIMEOUT) ||
                       ((e->i2c->ErrorCode & HAL_I2C_ERROR_TIMEOUT) != 0U)) {
                r = AS5600_ERROR_TIMEOUT;
            } else if ((e->i2c->ErrorCode & HAL_I2C_ERROR_AF) != 0U) {
                r = AS5600_ERROR_NACK;
            } else {
                r = AS5600_ERROR_IO;
            }
            mark_failed(e, r);
            return;
        }
    }
    /* Slow filter 8x for low noise at standstill, fast filter (6 LSB) for a
     * short lag while the motor turns. Volatile write: OTP is not touched. */
    (void)as5600_default_config(&cfg);
    cfg.slow_filter = AS5600_SLOW_FILTER_8X;
    cfg.fast_filter = AS5600_FAST_FILTER_6_LSB;
    r = as5600_write_config(&e->dev, &cfg, ENC_CONF_TIMEOUT_MS);
    if (r == AS5600_OK) {
        r = read_diag(e);
    }
    e->info.last_result = r;
    if ((r == AS5600_OK) || (r == AS5600_ERROR_MAGNET_WEAK) || (r == AS5600_ERROR_MAGNET_STRONG)) {
        enc_track_reset(&e->track);
        as5600_observer_reset(&e->obs);
        e->has_cyccnt = false;
        e->info.vel_dps = 0.0f;
        e->info.error_run = 0U;
        e->info.healthy = true;
        e->info.epoch++;
    } else {
        mark_failed(e, r);
    }
}

void encoder_init(uint8_t count, I2C_HandleTypeDef *const buses[])
{
    uint8_t i;

    dwt_enable();
    g_enc_count = (count > ENCODER_MAX) ? ENCODER_MAX : count;
    for (i = 0U; i < g_enc_count; i++) {
        enc_t *e = &g_enc[i];
        memset(e, 0, sizeof(*e));
        as5600_lut_reset(&e->lut);
        (void)as5600_observer_init(&e->obs, AS5600_OBSERVER_DEFAULT_BW_HZ, 0.002f);
        if ((as5600_lut_store_load(as5600_stm32_flash_ops(),
                                   encoder_store_axis(i), &e->lut) == AS5600_OK) &&
            as5600_lut_is_monotone(&e->lut)) {
            e->info.lut_valid  = true;
            e->info.lut_source = 1U;
            e->info.lut_crc32  = e->lut.crc32;
        } else {
            as5600_lut_reset(&e->lut);
            e->info.lut_valid  = false;
            e->info.lut_source = 0U;
            e->info.lut_crc32  = 0U;
        }
        e->i2c = buses[i];
        if (e->i2c == NULL) {
            continue;
        }
        bus_recover(e->i2c);
        start(e);
    }
}

static void record_sample(enc_t *e, uint16_t raw, int32_t pos, uint32_t cyc, uint32_t now)
{
    const uint16_t cal = e->info.lut_valid
        ? as5600_lut_apply(&e->lut, raw)
        : raw;
    float dt_s = 0.002f;

    if (e->has_cyccnt && (SystemCoreClock > 0U)) {
        const float measured = (float)(uint32_t)(cyc - e->t_last_cyccnt) / (float)SystemCoreClock;
        if ((measured >= AS5600_OBSERVER_MIN_DT_S) && (measured <= AS5600_OBSERVER_MAX_DT_S)) {
            dt_s = measured;
        }
    }
    e->t_last_cyccnt = cyc;
    e->has_cyccnt = true;
    (void)as5600_observer_update(&e->obs, cal, dt_s, 0.0f);
    e->info.raw_uncal = raw;
    e->info.raw       = cal;
    e->info.counts    = enc_track_update(&e->track, cal);
    e->info.vel_dps   = as5600_observer_velocity_dps(&e->obs);
    e->info.pos_snapshot = pos;
    e->info.seq++;
    e->info.t_last_ok = now;
    e->info.error_run = 0U;
}

void encoder_poll(void)
{
    uint8_t i;

    /* Fast path: when both buses are healthy, clock I2C4 and I2C1 in parallel
     * (~304 us vs ~1006 us sequential) so 500 Hz and 1 kHz telemetry stay inside budget. */
    if ((g_enc_count >= 2U) &&
        g_enc[0].info.bound && g_enc[0].info.healthy &&
        g_enc[1].info.bound && g_enc[1].info.healthy) {
        uint16_t raw0 = 0U;
        uint16_t raw1 = 0U;
        const int32_t pos0 = stepgen_position(0U);
        const int32_t pos1 = stepgen_position(1U);
        if (as5600_stm32_hal_read_raw_dual_concurrent(
                &g_enc[0].port, &g_enc[1].port, &raw0, &raw1,
                ENC_READ_TIMEOUT_MS) == AS5600_OK) {
            const uint32_t cyc = DWT->CYCCNT;
            const uint32_t now = HAL_GetTick();
            record_sample(&g_enc[0], raw0, pos0, cyc, now);
            record_sample(&g_enc[1], raw1, pos1, cyc, now);
            return;
        }
        /* Fall through to per-axis reads to isolate which bus errored. */
    }

    for (i = 0U; i < g_enc_count; i++) {
        enc_t *e = &g_enc[i];
        uint16_t raw = 0U;
        int32_t pos;
        as5600_result_t r;

        if (!e->info.bound || !e->info.healthy) {
            continue;
        }
        pos = stepgen_position(i); /* commanded position at the time of reading */
        r = as5600_read_raw_angle(&e->dev, &raw, ENC_READ_TIMEOUT_MS);
        if (r == AS5600_OK) {
            record_sample(e, raw, pos, DWT->CYCCNT, HAL_GetTick());
        } else {
            e->info.errors++;
            e->info.last_result = r;
            e->info.error_run++;
            if (e->info.error_run >= ENC_ERROR_LIMIT) {
                mark_failed(e, r);
            }
        }
    }
}

void encoder_poll_diag(void)
{
    enc_t *e;
    as5600_result_t r;

    if (g_enc_count == 0U) {
        return;
    }
    /* Staggered round-robin: poll 1 encoder per call so I2C diag never stalls both buses at once. */
    e = &g_enc[g_diag_rr++ % g_enc_count];
    if (e->i2c == NULL) {
        return;
    }
    if (!e->info.bound || !e->info.healthy) {
        if ((HAL_GetTick() - e->t_retry) >= ENC_RETRY_MS) {
            e->info.recoveries++;
            if ((e->info.last_result == AS5600_ERROR_BUSY) ||
                __HAL_I2C_GET_FLAG(e->i2c, I2C_FLAG_BUSY)) {
                bus_recover(e->i2c);
            }
            start(e);
        }
        return;
    }
    r = read_diag(e);
    if (r == AS5600_ERROR_NO_MAGNET) {
        mark_failed(e, r);
    } else if (!is_magnet_result(r) && (r != AS5600_OK)) {
        e->info.errors++;
        e->info.error_run++;
        e->info.last_result = r;
        if (e->info.error_run >= ENC_ERROR_LIMIT) {
            mark_failed(e, r);
        }
    }
}

bool encoder_sample(uint8_t ax, axis_enc_sample_t *sample)
{
    const enc_t *e;

    if ((ax >= g_enc_count) || (sample == NULL)) {
        return false;
    }
    e = &g_enc[ax];
    if (!e->info.healthy || (e->info.seq == 0U) ||
        ((HAL_GetTick() - e->info.t_last_ok) > ENC_FRESH_MS)) {
        return false;
    }
    sample->counts = e->info.counts;
    sample->pos = e->info.pos_snapshot;
    sample->epoch = e->info.epoch;
    sample->seq = e->info.seq;
    return true;
}

const encoder_info_t *encoder_info(uint8_t ax)
{
    return (ax < g_enc_count) ? &g_enc[ax].info : NULL;
}

const char *encoder_result_name(as5600_result_t r)
{
    switch (r) {
    case AS5600_OK:                   return "ok";
    case AS5600_ERROR_ARGUMENT:       return "argument";
    case AS5600_ERROR_NOT_INITIALIZED:return "not initialised";
    case AS5600_ERROR_CONTEXT:        return "context";
    case AS5600_ERROR_BUSY:           return "I2C busy";
    case AS5600_ERROR_TIMEOUT:        return "I2C timeout";
    case AS5600_ERROR_NACK:           return "no ACK (not connected?)";
    case AS5600_ERROR_IO:             return "I2C error";
    case AS5600_ERROR_LOCK:           return "lock";
    case AS5600_ERROR_UNLOCK:         return "unlock";
    case AS5600_ERROR_VERIFY:         return "verify";
    case AS5600_ERROR_DATA:           return "data";
    case AS5600_ERROR_NO_MAGNET:      return "no magnet";
    case AS5600_ERROR_MAGNET_WEAK:    return "magnet too weak";
    case AS5600_ERROR_MAGNET_STRONG:  return "magnet too strong";
    default:                          return "?";
    }
}

uint8_t encoder_store_axis(uint8_t ax)
{
    return (ax == APP_AXIS_X) ? AS5600_LUT_STORE_AXIS_X : AS5600_LUT_STORE_AXIS_Z;
}

bool encoder_read_raw_uncal(uint8_t ax, uint16_t *out_raw)
{
    enc_t *e;

    if ((ax >= g_enc_count) || (out_raw == NULL)) {
        return false;
    }
    e = &g_enc[ax];
    if (!e->info.bound || !e->info.healthy) {
        return false;
    }
    return as5600_read_raw_angle(&e->dev, out_raw, ENC_READ_TIMEOUT_MS) == AS5600_OK;
}

bool encoder_lut_set(uint8_t ax, const as5600_lut_t *lut, bool save_flash,
                     as5600_result_t *out_err)
{
    enc_t *e;
    as5600_result_t r = AS5600_OK;

    if ((ax >= g_enc_count) || (lut == NULL) || !as5600_lut_is_valid(lut) ||
        !as5600_lut_is_monotone(lut)) {
        if (out_err != NULL) {
            *out_err = AS5600_ERROR_ARGUMENT;
        }
        return false;
    }
    e = &g_enc[ax];
    if (save_flash) {
        r = as5600_lut_store_save_axis(as5600_stm32_flash_ops(),
                                       encoder_store_axis(ax), lut);
        if (out_err != NULL) {
            *out_err = r;
        }
        if (r != AS5600_OK) {
            return false;
        }
    } else if (out_err != NULL) {
        *out_err = AS5600_OK;
    }
    e->lut             = *lut;
    e->info.lut_valid  = true;
    e->info.lut_source = save_flash ? 1U : 2U;
    e->info.lut_crc32  = lut->crc32;
    enc_track_reset(&e->track);
    as5600_observer_reset(&e->obs);
    e->has_cyccnt = false;
    e->info.vel_dps = 0.0f;
    e->info.epoch++;
    return true;
}

bool encoder_lut_clear(uint8_t ax, as5600_result_t *out_err)
{
    as5600_result_t r;

    if (ax >= g_enc_count) {
        if (out_err != NULL) {
            *out_err = AS5600_ERROR_ARGUMENT;
        }
        return false;
    }
    r = as5600_lut_store_clear_axis(as5600_stm32_flash_ops(),
                                    encoder_store_axis(ax));
    if (out_err != NULL) {
        *out_err = r;
    }
    encoder_lut_clear_ram(ax);
    return r == AS5600_OK;
}

void encoder_lut_clear_ram(uint8_t ax)
{
    enc_t *e;

    if (ax >= g_enc_count) {
        return;
    }
    e = &g_enc[ax];
    as5600_lut_reset(&e->lut);
    e->info.lut_valid  = false;
    e->info.lut_source = 0U;
    e->info.lut_crc32  = 0U;
    enc_track_reset(&e->track);
    as5600_observer_reset(&e->obs);
    e->has_cyccnt = false;
    e->info.vel_dps = 0.0f;
    e->info.epoch++;
}

const as5600_lut_t *encoder_lut_get(uint8_t ax)
{
    if (ax >= g_enc_count) {
        return NULL;
    }
    return &g_enc[ax].lut;
}

const char *encoder_lut_source_name(uint8_t src)
{
    switch (src) {
    case 1U: return "flash";
    case 2U: return "ram";
    default: return "off";
    }
}
