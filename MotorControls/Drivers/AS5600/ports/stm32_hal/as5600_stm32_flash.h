#ifndef AS5600_STM32_FLASH_H
#define AS5600_STM32_FLASH_H

#include "as5600_lut_store.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * STM32H723ZET6 internal Flash Sector 3 backend for as5600_lut_store.
 * Sector 3: 0x08060000 .. 0x0807FFFF (128 KB, Bank 1, reserved in linker script).
 */
#define AS5600_STM32H7_CAL_FLASH_ADDR   UINT32_C(0x08060000)
#define AS5600_STM32H7_CAL_FLASH_SIZE   UINT32_C(0x00020000)

/* Return a pointer to the static STM32H7 Flash ops vtable for Sector 3. */
const as5600_lut_flash_ops_t *as5600_stm32_flash_ops(void);

#ifdef __cplusplus
}
#endif

#endif
