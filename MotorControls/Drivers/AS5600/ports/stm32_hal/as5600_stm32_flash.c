#include "as5600_stm32_flash.h"

#include <string.h>

#if defined(__has_include)
#if __has_include("stm32h7xx_hal.h")
#include "stm32h7xx_hal.h"
#elif __has_include("stm32f4xx_hal.h")
#include "stm32f4xx_hal.h"
#else
#error "Unsupported STM32 HAL header for as5600_stm32_flash.c"
#endif
#else
#include "stm32h7xx_hal.h"
#endif

static bool stm32_flash_read(void *context, uint32_t offset, uint8_t *dst, size_t len)
{
    (void)context;
    if ((dst == NULL) || (len > (size_t)AS5600_STM32H7_CAL_FLASH_SIZE) ||
        (offset > (AS5600_STM32H7_CAL_FLASH_SIZE - (uint32_t)len)))
    {
        return false;
    }
#if defined(FLASH_FLAG_DBECCERR_BANK1) && defined(FLASH_FLAG_SNECCERR_BANK1)
    __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_SNECCERR_BANK1 | FLASH_FLAG_DBECCERR_BANK1);
#endif

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        const uintptr_t addr = (uintptr_t)(AS5600_STM32H7_CAL_FLASH_ADDR + offset);
        const uintptr_t aligned = addr & ~(uintptr_t)31U;
        const size_t span = (size_t)((addr - aligned) + len + 31U) & ~(size_t)31U;
        SCB_InvalidateDCache_by_Addr((uint32_t *)aligned, (int32_t)span);
    }
#endif

    (void)memcpy(
        dst,
        (const void *)(uintptr_t)(AS5600_STM32H7_CAL_FLASH_ADDR + offset),
        len);

#if defined(FLASH_FLAG_DBECCERR_BANK1) && defined(FLASH_FLAG_SNECCERR_BANK1)
    if ((FLASH->SR1 & FLASH_FLAG_DBECCERR_BANK1) != 0U)
    {
        __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_DBECCERR_BANK1 | FLASH_FLAG_SNECCERR_BANK1);
        return false;
    }
    if ((FLASH->SR1 & FLASH_FLAG_SNECCERR_BANK1) != 0U)
    {
        __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_SNECCERR_BANK1);
    }
#endif
    return true;
}

static bool stm32_flash_erase_sector(void *context)
{
#if defined(FLASH_TYPEPROGRAM_FLASHWORD) && defined(FLASH_SECTOR_3)
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_error = UINT32_C(0xFFFFFFFF);
    HAL_StatusTypeDef st = HAL_ERROR;

    (void)context;
    (void)memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = FLASH_SECTOR_3;
    erase.NbSectors = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);
    st = HAL_FLASHEx_Erase(&erase, &sector_error);
    (void)HAL_FLASH_Lock();

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_InvalidateDCache_by_Addr(
            (uint32_t *)(uintptr_t)AS5600_STM32H7_CAL_FLASH_ADDR,
            (int32_t)AS5600_STM32H7_CAL_FLASH_SIZE);
    }
#endif

    return (st == HAL_OK) && (sector_error == UINT32_C(0xFFFFFFFF));
#else
    (void)context;
    return false;
#endif
}

static bool stm32_flash_program_flashword(
    void *context,
    uint32_t offset,
    const uint8_t data32[32])
{
#if defined(FLASH_TYPEPROGRAM_FLASHWORD)
    uint32_t aligned_buf[8];
    HAL_StatusTypeDef st = HAL_ERROR;
    uint32_t flash_addr = 0U;

    (void)context;
    if ((data32 == NULL) || ((offset & 31U) != 0U) ||
        (offset > (AS5600_STM32H7_CAL_FLASH_SIZE - AS5600_LUT_STORE_FLASHWORD)))
    {
        return false;
    }

    (void)memcpy(aligned_buf, data32, sizeof(aligned_buf));
    flash_addr = AS5600_STM32H7_CAL_FLASH_ADDR + offset;

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);
    st = HAL_FLASH_Program(
        FLASH_TYPEPROGRAM_FLASHWORD,
        flash_addr,
        (uint32_t)(uintptr_t)aligned_buf);
    (void)HAL_FLASH_Lock();

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_InvalidateDCache_by_Addr((uint32_t *)(uintptr_t)flash_addr, 32);
    }
#endif

    return st == HAL_OK;
#else
    (void)context;
    (void)offset;
    (void)data32;
    return false;
#endif
}

static const as5600_lut_flash_ops_t k_stm32_flash_ops = {
    NULL,
    stm32_flash_read,
    stm32_flash_erase_sector,
    stm32_flash_program_flashword,
    AS5600_STM32H7_CAL_FLASH_SIZE,
};

const as5600_lut_flash_ops_t *as5600_stm32_flash_ops(void)
{
    return &k_stm32_flash_ops;
}
