#include "as5600_stm32_hal.h"

#include <stddef.h>

#define AS5600_HAL_REG_RAW_ANGLE UINT8_C(0x0C)

static as5600_stm32_hal_t *stm32_context_mut(void *context)
{
    return (as5600_stm32_hal_t *)context;
}

static const as5600_stm32_hal_t *stm32_context(const void *context)
{
    return (const as5600_stm32_hal_t *)context;
}

static bool transfer_is_valid(
    const as5600_stm32_hal_t *port, uint8_t address, uint16_t length,
    uint32_t timeout_ms)
{
    return (port != NULL) && (port->i2c != NULL) &&
           (address == AS5600_I2C_ADDRESS) &&
           ((length == UINT16_C(1)) || (length == UINT16_C(2))) &&
           (timeout_ms > 0U) && (timeout_ms <= AS5600_TIMEOUT_MAX_MS);
}

static as5600_result_t translate_hal_result(
    const I2C_HandleTypeDef *i2c, HAL_StatusTypeDef status)
{
    as5600_result_t result = AS5600_ERROR_IO;

    switch (status)
    {
        case HAL_OK:
            result = AS5600_OK;
            break;
        case HAL_BUSY:
            result = AS5600_ERROR_BUSY;
            break;
        case HAL_TIMEOUT:
            result = AS5600_ERROR_TIMEOUT;
            break;
        case HAL_ERROR:
            if ((i2c->ErrorCode & HAL_I2C_ERROR_TIMEOUT) != 0U)
            {
                result = AS5600_ERROR_TIMEOUT;
            }
            else if (i2c->ErrorCode == HAL_I2C_ERROR_AF)
            {
                result = AS5600_ERROR_NACK;
            }
            else
            {
                result = AS5600_ERROR_IO;
            }
            break;
        default:
            result = AS5600_ERROR_IO;
            break;
    }

    return result;
}

static as5600_result_t stm32_read(
    void *context, uint8_t address, uint8_t reg, uint8_t *data,
    uint16_t length, uint32_t timeout_ms)
{
    as5600_stm32_hal_t *port = stm32_context_mut(context);
    as5600_result_t result = AS5600_ERROR_ARGUMENT;

    if (transfer_is_valid(port, address, length, timeout_ms) && (data != NULL))
    {
        const uint16_t hal_address = (uint16_t)((uint32_t)address << 1U);
        HAL_StatusTypeDef status = HAL_ERROR;

        if (port->pointer_cache_enabled && port->raw_angle_pointer_armed &&
            (reg == AS5600_HAL_REG_RAW_ANGLE) && (length == UINT16_C(2)))
        {
            status = HAL_I2C_Master_Receive(
                port->i2c, hal_address, data, length, timeout_ms);
            if (status != HAL_OK)
            {
                port->raw_angle_pointer_armed = false;
            }
        }
        else
        {
            status = HAL_I2C_Mem_Read(
                port->i2c, hal_address, (uint16_t)reg, I2C_MEMADD_SIZE_8BIT,
                data, length, timeout_ms);
            port->raw_angle_pointer_armed =
                (status == HAL_OK) && (reg == AS5600_HAL_REG_RAW_ANGLE) &&
                (length == UINT16_C(2));
        }

        result = translate_hal_result(port->i2c, status);
    }

    return result;
}

static as5600_result_t stm32_write(
    void *context, uint8_t address, uint8_t reg, const uint8_t *data,
    uint16_t length, uint32_t timeout_ms)
{
    as5600_stm32_hal_t *port = stm32_context_mut(context);
    as5600_result_t result = AS5600_ERROR_ARGUMENT;

    if (transfer_is_valid(port, address, length, timeout_ms) && (data != NULL))
    {
        uint8_t buffer[2] = {0U, 0U};
        const uint16_t hal_address = (uint16_t)((uint32_t)address << 1U);
        HAL_StatusTypeDef status = HAL_ERROR;

        port->raw_angle_pointer_armed = false;
        /* HAL's write signature is mutable; never cast away caller constness. */
        buffer[0] = data[0];
        if (length == UINT16_C(2))
        {
            buffer[1] = data[1];
        }
        status = HAL_I2C_Mem_Write(
            port->i2c, hal_address, (uint16_t)reg, I2C_MEMADD_SIZE_8BIT,
            buffer, length, timeout_ms);
        result = translate_hal_result(port->i2c, status);
    }

    return result;
}

static uint32_t stm32_now(void *context)
{
    (void)context;
    return HAL_GetTick();
}

static as5600_result_t stm32_check_context(void *context)
{
    const as5600_stm32_hal_t *port = stm32_context(context);
    as5600_result_t result = AS5600_ERROR_CONTEXT;

    /* Polling requires privileged thread mode and an interrupt-driven tick. */
    if ((port != NULL) && (__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) &&
        (__get_BASEPRI() == 0U) && (__get_FAULTMASK() == 0U) &&
        ((__get_CONTROL() & UINT32_C(1)) == 0U) &&
        (HAL_GetTickFreq() == HAL_TICK_FREQ_1KHZ))
    {
        result = AS5600_OK;
        if (port->synchronized)
        {
            result = port->synchronization.check_context(
                port->synchronization.context);
        }
    }

    return result;
}

static as5600_result_t stm32_lock(void *context, uint32_t timeout_ms)
{
    const as5600_stm32_hal_t *port = stm32_context(context);

    return port->synchronization.lock(
        port->synchronization.context, timeout_ms);
}

static as5600_result_t stm32_unlock(void *context)
{
    const as5600_stm32_hal_t *port = stm32_context(context);

    return port->synchronization.unlock(port->synchronization.context);
}

static as5600_result_t stm32_delay(
    void *context, uint32_t minimum_ms, uint32_t timeout_ms)
{
    const as5600_stm32_hal_t *port = stm32_context(context);
    as5600_result_t result = AS5600_ERROR_ARGUMENT;

    if ((port != NULL) && (minimum_ms > 0U) &&
        (timeout_ms > 0U) && (timeout_ms <= AS5600_TIMEOUT_MAX_MS))
    {
        result = AS5600_ERROR_TIMEOUT;
        if (minimum_ms < timeout_ms)
        {
            if (port->synchronized)
            {
                result = port->synchronization.delay_ms(
                    port->synchronization.context, minimum_ms, timeout_ms);
            }
            else
            {
                HAL_Delay(minimum_ms);
                result = AS5600_OK;
            }
        }
    }

    return result;
}

as5600_result_t as5600_stm32_hal_init(
    as5600_t *device, as5600_stm32_hal_t *port, I2C_HandleTypeDef *i2c,
    const as5600_sync_t *synchronization)
{
    as5600_result_t result = AS5600_ERROR_ARGUMENT;
    bool synchronization_valid = true;

    if (synchronization != NULL)
    {
        synchronization_valid =
            (synchronization->check_context != NULL) &&
            (synchronization->lock != NULL) &&
            (synchronization->unlock != NULL) &&
            (synchronization->delay_ms != NULL);
    }
    if ((device != NULL) && (port != NULL) && (i2c != NULL) &&
        synchronization_valid)
    {
        if ((i2c->Instance != NULL) &&
            (i2c->Init.AddressingMode == I2C_ADDRESSINGMODE_7BIT) &&
#if defined(I2C_TIMINGR_SCLL)
            (i2c->Init.Timing != 0U) &&
#else
            (i2c->Init.ClockSpeed > 0U) &&
            (i2c->Init.ClockSpeed <= UINT32_C(400000)) &&
#endif
            (i2c->State == HAL_I2C_STATE_READY))
        {
            as5600_t candidate_device = {0};
            as5600_stm32_hal_t candidate_port = {0};
            as5600_bus_t bus = {0};

            candidate_port.i2c = i2c;
            candidate_port.synchronized = (synchronization != NULL);
            if (synchronization != NULL)
            {
                candidate_port.synchronization = *synchronization;
            }
            bus.context = port;
            bus.read = stm32_read;
            bus.write = stm32_write;
            bus.now_ms = stm32_now;
            bus.check_context = stm32_check_context;
            bus.delay_ms = stm32_delay;
            if (synchronization != NULL)
            {
                bus.lock = stm32_lock;
                bus.unlock = stm32_unlock;
            }
            result = as5600_init(&candidate_device, &bus);
            if (result == AS5600_OK)
            {
                *port = candidate_port;
                *device = candidate_device;
            }
        }
    }

    return result;
}

void as5600_stm32_hal_set_pointer_cache(as5600_stm32_hal_t *port, bool enable)
{
    if (port != NULL)
    {
        port->pointer_cache_enabled = enable;
        if (!enable)
        {
            port->raw_angle_pointer_armed = false;
        }
    }
}

void as5600_stm32_hal_invalidate_pointer_cache(as5600_stm32_hal_t *port)
{
    if (port != NULL)
    {
        port->raw_angle_pointer_armed = false;
    }
}

as5600_result_t as5600_stm32_hal_start_raw_angle_it(as5600_stm32_hal_t *port)
{
    if ((port == NULL) || (port->i2c == NULL))
    {
        return AS5600_ERROR_ARGUMENT;
    }
    if ((port->async_state == (uint8_t)AS5600_ASYNC_BUSY) ||
        (port->i2c->State != HAL_I2C_STATE_READY))
    {
        return AS5600_ERROR_BUSY;
    }

    const uint16_t hal_address = (uint16_t)((uint32_t)AS5600_I2C_ADDRESS << 1U);
    HAL_StatusTypeDef status = HAL_ERROR;

    port->async_state = (uint8_t)AS5600_ASYNC_BUSY;
    port->async_result = AS5600_ERROR_BUSY;

    if (port->pointer_cache_enabled && port->raw_angle_pointer_armed)
    {
        status = HAL_I2C_Master_Receive_IT(
            port->i2c, hal_address, port->async_rx, UINT16_C(2));
    }
    else
    {
        status = HAL_I2C_Mem_Read_IT(
            port->i2c, hal_address, (uint16_t)AS5600_HAL_REG_RAW_ANGLE,
            I2C_MEMADD_SIZE_8BIT, port->async_rx, UINT16_C(2));
    }

    if (status != HAL_OK)
    {
        port->async_state = (uint8_t)AS5600_ASYNC_IDLE;
        port->raw_angle_pointer_armed = false;
        return translate_hal_result(port->i2c, status);
    }

    return AS5600_OK;
}

void as5600_stm32_hal_on_rx_complete(as5600_stm32_hal_t *port)
{
    if ((port != NULL) && (port->async_state == (uint8_t)AS5600_ASYNC_BUSY))
    {
        const uint16_t raw = (uint16_t)(
            (((uint16_t)port->async_rx[0] & UINT16_C(0x0F)) << 8U) |
            (uint16_t)port->async_rx[1]);
        port->async_raw_angle = raw;
        port->raw_angle_pointer_armed = true;
        port->async_result = AS5600_OK;
        port->async_state = (uint8_t)AS5600_ASYNC_DONE;
    }
}

void as5600_stm32_hal_on_error(as5600_stm32_hal_t *port)
{
    if ((port != NULL) && (port->async_state == (uint8_t)AS5600_ASYNC_BUSY))
    {
        port->raw_angle_pointer_armed = false;
        port->async_result = translate_hal_result(port->i2c, HAL_ERROR);
        port->async_state = (uint8_t)AS5600_ASYNC_ERROR;
    }
}

bool as5600_stm32_hal_take_raw_angle_it(
    as5600_stm32_hal_t *port, uint16_t *angle, as5600_result_t *result)
{
    if (port == NULL)
    {
        return false;
    }
    if ((port->async_state != (uint8_t)AS5600_ASYNC_DONE) &&
        (port->async_state != (uint8_t)AS5600_ASYNC_ERROR))
    {
        return false;
    }

    const as5600_result_t res = port->async_result;
    if ((res == AS5600_OK) && (angle != NULL))
    {
        *angle = port->async_raw_angle;
    }
    if (result != NULL)
    {
        *result = res;
    }
    port->async_state = (uint8_t)AS5600_ASYNC_IDLE;
    return true;
}

/*
 * Abandon an in-flight IT read after a caller timeout. Runs with interrupts
 * masked so the completion ISR cannot interleave with the state check: if the
 * transfer is still BUSY here, HAL has not finished it, so the handle is in
 * master/mem RX mode and HAL_I2C_Master_Abort_IT (NACK + STOP) is valid and
 * returns the handle to READY via its abort-complete ISR. Without the abort
 * the handle would stay BUSY_RX and every later read would report BUSY.
 */
static void abort_raw_angle_it(as5600_stm32_hal_t *port)
{
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    port->raw_angle_pointer_armed = false;
    if (port->async_state == (uint8_t)AS5600_ASYNC_BUSY)
    {
        (void)HAL_I2C_Master_Abort_IT(
            port->i2c, (uint16_t)((uint32_t)AS5600_I2C_ADDRESS << 1U));
    }
    /* Drop a result that landed between the last poll and the timeout. */
    port->async_state = (uint8_t)AS5600_ASYNC_IDLE;
    __set_PRIMASK(primask);
}

as5600_result_t as5600_stm32_hal_read_raw_dual_concurrent(
    as5600_stm32_hal_t *port_a, as5600_stm32_hal_t *port_b,
    uint16_t *angle_a, uint16_t *angle_b, uint32_t timeout_ms)
{
    if ((port_a == NULL) || (port_b == NULL) || (port_a == port_b) ||
        (port_a->i2c == NULL) || (port_b->i2c == NULL) ||
        (port_a->i2c == port_b->i2c) ||
        (angle_a == NULL) || (angle_b == NULL) ||
        (timeout_ms == 0U) || (timeout_ms > AS5600_TIMEOUT_MAX_MS))
    {
        return AS5600_ERROR_ARGUMENT;
    }

    const uint32_t started_ms = HAL_GetTick();
    const as5600_result_t start_a = as5600_stm32_hal_start_raw_angle_it(port_a);
    if (start_a != AS5600_OK)
    {
        return start_a;
    }

    const as5600_result_t start_b = as5600_stm32_hal_start_raw_angle_it(port_b);
    bool done_a = false;
    bool done_b = (start_b != AS5600_OK);
    as5600_result_t res_a = AS5600_ERROR_TIMEOUT;
    as5600_result_t res_b = start_b;
    uint16_t val_a = 0U;
    uint16_t val_b = 0U;

    for (;;)
    {
        if (!done_a)
        {
            done_a = as5600_stm32_hal_take_raw_angle_it(port_a, &val_a, &res_a);
        }
        if (!done_b)
        {
            done_b = as5600_stm32_hal_take_raw_angle_it(port_b, &val_b, &res_b);
        }
        if (done_a && done_b)
        {
            break;
        }
        if ((HAL_GetTick() - started_ms) >= timeout_ms)
        {
            if (!done_a)
            {
                abort_raw_angle_it(port_a);
            }
            if (!done_b)
            {
                abort_raw_angle_it(port_b);
            }
            return AS5600_ERROR_TIMEOUT;
        }
    }

    if (res_a != AS5600_OK)
    {
        return res_a;
    }
    if (res_b != AS5600_OK)
    {
        return res_b;
    }
    *angle_a = val_a;
    *angle_b = val_b;
    return AS5600_OK;
}
