/**
 * @file    crc16.h
 * @brief   通用 CRC-16/MODBUS 校验计算工具 (纯软件零硬件依赖，全工程共用)
 * @details 多项式：0xA001 (0x8005 反转)，初始值：0xFFFF，结果不异或。
 *          供 storage_manager 参数存盘校验与 app_ble_proto 蓝牙协议帧校验共用。
 */

#ifndef __CRC16_H
#define __CRC16_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  在已有 CRC16 初值上增量计算一段字节的 CRC-16/MODBUS (支持多段拼接校验)
 * @param  init_crc: 初始校验值 (首段传 0xFFFF，续段传上一段返回值)
 * @param  data    : 待校验字节数组指针
 * @param  len     : 待校验字节长度
 * @retval 更新后的 16 位 CRC 校验码
 */
uint16_t CRC16_ModbusUpdate(uint16_t init_crc, const uint8_t *data, uint16_t len);

/**
 * @brief  一次性计算完整缓冲区的 CRC-16/MODBUS 校验码 (初值固定 0xFFFF)
 * @param  data: 待校验字节数组指针
 * @param  len : 待校验字节长度
 * @retval 16 位 CRC 校验码
 */
uint16_t CRC16_Modbus(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __CRC16_H */
