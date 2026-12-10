#ifndef AS5600_STM32_HAL_H
#define AS5600_STM32_HAL_H

#include "as5600.h"
#if __has_include("stm32h7xx_hal.h")
#include "stm32h7xx_hal.h"
#elif __has_include("stm32f4xx_hal.h")
#include "stm32f4xx_hal.h"
#else
#error "Unsupported STM32 HAL header"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    AS5600_ASYNC_IDLE = 0,
    AS5600_ASYNC_BUSY,
    AS5600_ASYNC_DONE,
    AS5600_ASYNC_ERROR
} as5600_async_state_t;

typedef struct
{
    I2C_HandleTypeDef *i2c;
    as5600_sync_t synchronization;
    bool synchronized;
    /*
     * AS5600 datasheet (DS000365 p. 13): RAW_ANGLE (0x0C) suppresses
     * auto-increment of the address pointer on reads, so repeated reads
     * can use a bare 2-byte Master Receive (~40% fewer I2C clocks).
     */
    bool pointer_cache_enabled;
    volatile bool raw_angle_pointer_armed;
    /* Non-blocking interrupt-driven transfer state (one per physical bus). */
    uint8_t async_rx[2];
    volatile uint8_t async_state;
    volatile as5600_result_t async_result;
    volatile uint16_t async_raw_angle;
} as5600_stm32_hal_t;

/*
 * Call after HAL/I2C initialization, before sharing these objects.
 * synchronization == NULL is restricted to single-caller bare-metal use.
 * I2C must use 7-bit addressing, <=400 kHz, and a running 1 ms HAL timebase.
 */
as5600_result_t as5600_stm32_hal_init(
    as5600_t *device, as5600_stm32_hal_t *port, I2C_HandleTypeDef *i2c,
    const as5600_sync_t *synchronization);

/* Enable/disable zero-write RAW_ANGLE (0x0C) address-pointer caching. */
void as5600_stm32_hal_set_pointer_cache(as5600_stm32_hal_t *port, bool enable);

/* Invalidate cached 0x0C pointer after external direct I2C bus access. */
void as5600_stm32_hal_invalidate_pointer_cache(as5600_stm32_hal_t *port);

/*
 * Start a non-blocking interrupt-driven RAW_ANGLE (0x0C) read on this bus.
 * Uses bare 2-byte HAL_I2C_Master_Receive_IT when pointer cache is armed,
 * else HAL_I2C_Mem_Read_IT(0x0C) to arm the pointer automatically.
 */
as5600_result_t as5600_stm32_hal_start_raw_angle_it(as5600_stm32_hal_t *port);

/* ISR callbacks: invoke from HAL_I2C_MasterRxCpltCallback / MemRxCplt / Error. */
void as5600_stm32_hal_on_rx_complete(as5600_stm32_hal_t *port);
void as5600_stm32_hal_on_error(as5600_stm32_hal_t *port);

/*
 * Consume a finished non-blocking RAW_ANGLE read. Returns true if a transfer
 * completed (with *result = AS5600_OK and *angle updated on success, or error
 * status in *result), and resets async_state to AS5600_ASYNC_IDLE.
 */
bool as5600_stm32_hal_take_raw_angle_it(
    as5600_stm32_hal_t *port, uint16_t *angle, as5600_result_t *result);

/*
 * Read RAW_ANGLE from two independent I2C buses concurrently via IT.
 * Both transfers launch back-to-back so both hardware peripherals clock in
 * parallel. Requires I2C EV/ER IRQs enabled and routed to on_rx_complete/on_error.
 * On AS5600_ERROR_TIMEOUT, any still-pending transfer is aborted with
 * HAL_I2C_Master_Abort_IT (IRQs briefly masked) and its 0x0C pointer cache is
 * invalidated; the bus becomes usable again once HAL's abort ISR completes.
 */
as5600_result_t as5600_stm32_hal_read_raw_dual_concurrent(
    as5600_stm32_hal_t *port_a, as5600_stm32_hal_t *port_b,
    uint16_t *angle_a, uint16_t *angle_b, uint32_t timeout_ms);
#ifdef __cplusplus
}
#endif

#endif
