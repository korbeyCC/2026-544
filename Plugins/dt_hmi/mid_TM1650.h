#ifndef __MID_TM1650_H
#define __MID_TM1650_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* TM1650 软件 I2C 通信引脚定义 (可根据实际硬件原理图在 main.h 或此处修改) */
#ifndef TM1650_SCL_GPIO_Port
#define TM1650_SCL_GPIO_Port GPIOB
#define TM1650_SCL_Pin       GPIO_PIN_8
#endif

#ifndef TM1650_SDA_GPIO_Port
#define TM1650_SDA_GPIO_Port GPIOB
#define TM1650_SDA_Pin       GPIO_PIN_9
#endif

void MID_TM1650_Init(void);
void MID_TM1650_Write(uint8_t addr, uint8_t data);
uint8_t MID_TM1650_ReadKey(void);
void MID_TM1650_DisplayWrite(uint8_t *seg_data, uint8_t len);

#endif /* __MID_TM1650_H */
