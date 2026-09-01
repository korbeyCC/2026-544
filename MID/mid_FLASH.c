#include "mid_FLASH.h"
#include "bsp_FLASH.h"

void MID_FLASH_Unlock(void)
{
    BSP_FLASH_Unlock();
}

void MID_FLASH_Lock(void)
{
    BSP_FLASH_Lock();
}

void MID_FLASH_ErasePage(uint32_t Address)
{
    BSP_FLASH_ErasePage(Address);
}

/**
 * @brief  根据页索引偏移求解物理 Flash 页面绝对地址
 * @param  Add_ID: 倒数第几个扇区 (0 表示倒数第 1 个扇区)
 */
uint32_t MID_FLASH_AddressTransition(uint8_t Add_ID)
{
    return FLASH_SAVE_ADDR - (uint32_t)Add_ID * STM32_SECTOR_SIZE;
}

void MID_FLASH_WrithData(uint32_t *Address, uint16_t Length, uint16_t *Data)
{
    while (Length)
    {
        BSP_FLASH_WriteHALFWORD((*Address), (*Data));
        (*Address) += 2;
        Data++;
        Length = (Length >= 2) ? (Length - 2) : 0;
    }
}

void MID_FLASH_ReadData(uint32_t *Address, uint16_t Length, uint16_t *Data)
{
    while (Length)
    {
        (*Data) = BSP_FLASH_ReadHALFWORD((*Address));
        (*Address) += 2;
        Data++;
        Length = (Length >= 2) ? (Length - 2) : 0;
    }
}
