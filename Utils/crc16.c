/**
 * @file    crc16.c
 * @brief   通用 CRC-16/MODBUS 校验计算工具实现
 */

#include "crc16.h"
#include <stddef.h>

/**
 * @brief  在已有 CRC16 初值上增量计算一段字节的 CRC-16/MODBUS
 * @param  init_crc: 初始校验值 (首段传 0xFFFF，续段传上一段返回值)
 * @param  data    : 待校验字节数组指针
 * @param  len     : 待校验字节长度
 * @retval 更新后的 16 位 CRC 校验码
 */
uint16_t CRC16_ModbusUpdate(uint16_t init_crc, const uint8_t *data, uint16_t len)
{
    uint16_t crc = init_crc;

    if (data == NULL || len == 0u) {
        return crc;
    }

    for (uint16_t pos = 0u; pos < len; pos++) {
        crc ^= (uint16_t)data[pos];
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            if ((crc & 0x0001u) != 0u) {
                crc = (uint16_t)((crc >> 1u) ^ 0xA001u);
            } else {
                crc >>= 1u;
            }
        }
    }

    return crc;
}

/**
 * @brief  一次性计算完整缓冲区的 CRC-16/MODBUS 校验码 (初值 0xFFFF)
 * @param  data: 待校验字节数组指针
 * @param  len : 待校验字节长度
 * @retval 16 位 CRC 校验码
 */
uint16_t CRC16_Modbus(const uint8_t *data, uint16_t len)
{
    return CRC16_ModbusUpdate(0xFFFFu, data, len);
}
