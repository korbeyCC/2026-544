#ifndef __BSP_FLASH_H
#define __BSP_FLASH_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* 所选 STM32/CKS32 的 Flash 容量大小 (单位: K 字节) */
#ifndef STM32_FLASH_SIZE
#define STM32_FLASH_SIZE 64 /* 默认 STM32F103C8T6 为 64K */
#endif

#if STM32_FLASH_SIZE < 256
#define STM32_SECTOR_SIZE 1024 /* 中小容量器件 1 页为 1KB */
#else
#define STM32_SECTOR_SIZE 2048 /* 大容量器件 1 页为 2KB */
#endif

#define STM32_FLASH_BASE 0x08000000 /* Flash 起始基地址 */

/* 写入的 Flash 起始物理地址 (默认使用倒数第 1 个扇区) */
#define FLASH_SAVE_ADDR (STM32_FLASH_BASE + STM32_SECTOR_SIZE * (STM32_FLASH_SIZE - 1))

void BSP_FLASH_Unlock(void);
void BSP_FLASH_Lock(void);
void BSP_FLASH_ErasePage(uint32_t Address);
void BSP_FLASH_WriteHALFWORD(uint32_t Address, uint16_t Data);
uint16_t BSP_FLASH_ReadHALFWORD(uint32_t Address);

#endif /* __BSP_FLASH_H */
