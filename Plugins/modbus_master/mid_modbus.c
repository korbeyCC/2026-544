#include "mid_modbus.h"
#include <string.h>

#define MODBUS_TIMEOUT_MS 30

uint16_t MID_Modbus_CRC16(const uint8_t *pData, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)pData[pos];
        for (uint8_t i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

void MID_Modbus_InitMaster(Modbus_Master_t *master, UART_HandleTypeDef *huart, uint8_t slave_addr)
{
    if (master == NULL) return;
    memset(master, 0, sizeof(Modbus_Master_t));
    master->huart      = huart;
    master->slave_addr = slave_addr;
    master->state      = MODBUS_STATE_IDLE;
}

void MID_Modbus_SetMasterBaudRate(Modbus_Master_t *master, uint32_t baudrate)
{
    if (master == NULL || master->huart == NULL) return;
    master->huart->Init.BaudRate = baudrate;
    HAL_UART_Init(master->huart);
}

void MID_Modbus_WriteSingleRegNoWait(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value)
{
    if (master == NULL || master->huart == NULL) return;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = 0x06;
    master->tx_buf[2] = (uint8_t)(reg_addr >> 8);
    master->tx_buf[3] = (uint8_t)(reg_addr & 0xFF);
    master->tx_buf[4] = (uint8_t)(value >> 8);
    master->tx_buf[5] = (uint8_t)(value & 0xFF);

    uint16_t crc = MID_Modbus_CRC16(master->tx_buf, 6);
    master->tx_buf[6] = (uint8_t)(crc & 0xFF);
    master->tx_buf[7] = (uint8_t)(crc >> 8);

    HAL_UART_Transmit(master->huart, master->tx_buf, 8, 10);
}

bool MID_Modbus_WriteSingleReg(Modbus_Master_t *master, uint16_t reg_addr, uint16_t value, modbus_write_callback_t callback)
{
    if (master == NULL || master->huart == NULL || master->state != MODBUS_STATE_IDLE) {
        return false;
    }

    master->write_cb     = callback;
    master->last_ex_code = 0;
    master->rx_count     = 0;
    master->rx_complete  = 0;
    master->timeout_cnt  = 0;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = 0x06;
    master->tx_buf[2] = (uint8_t)(reg_addr >> 8);
    master->tx_buf[3] = (uint8_t)(reg_addr & 0xFF);
    master->tx_buf[4] = (uint8_t)(value >> 8);
    master->tx_buf[5] = (uint8_t)(value & 0xFF);

    uint16_t crc = MID_Modbus_CRC16(master->tx_buf, 6);
    master->tx_buf[6] = (uint8_t)(crc & 0xFF);
    master->tx_buf[7] = (uint8_t)(crc >> 8);

    master->state = MODBUS_STATE_WAIT_WRITE_RESP;
    HAL_UART_Transmit(master->huart, master->tx_buf, 8, 10);
    return true;
}

bool MID_Modbus_ReadRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, modbus_read_callback_t callback)
{
    if (master == NULL || master->huart == NULL || master->state != MODBUS_STATE_IDLE || reg_count == 0 || reg_count > 32) {
        return false;
    }

    master->read_cb          = callback;
    master->expected_reg_cnt = reg_count;
    master->rx_count         = 0;
    master->rx_complete      = 0;
    master->timeout_cnt      = 0;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = 0x03;
    master->tx_buf[2] = (uint8_t)(start_addr >> 8);
    master->tx_buf[3] = (uint8_t)(start_addr & 0xFF);
    master->tx_buf[4] = (uint8_t)(reg_count >> 8);
    master->tx_buf[5] = (uint8_t)(reg_count & 0xFF);

    uint16_t crc = MID_Modbus_CRC16(master->tx_buf, 6);
    master->tx_buf[6] = (uint8_t)(crc & 0xFF);
    master->tx_buf[7] = (uint8_t)(crc >> 8);

    master->state = MODBUS_STATE_WAIT_READ_RESP;
    HAL_UART_Transmit(master->huart, master->tx_buf, 8, 10);
    return true;
}

bool MID_Modbus_WriteMultipleRegs(Modbus_Master_t *master, uint16_t start_addr, uint16_t reg_count, const uint16_t *data, modbus_write_callback_t callback)
{
    if (master == NULL || master->huart == NULL || master->state != MODBUS_STATE_IDLE || reg_count == 0 || reg_count > 20 || data == NULL) {
        return false;
    }

    master->write_cb     = callback;
    master->last_ex_code = 0;
    master->rx_count     = 0;
    master->rx_complete  = 0;
    master->timeout_cnt  = 0;

    master->tx_buf[0] = master->slave_addr;
    master->tx_buf[1] = 0x10;
    master->tx_buf[2] = (uint8_t)(start_addr >> 8);
    master->tx_buf[3] = (uint8_t)(start_addr & 0xFF);
    master->tx_buf[4] = (uint8_t)(reg_count >> 8);
    master->tx_buf[5] = (uint8_t)(reg_count & 0xFF);
    master->tx_buf[6] = (uint8_t)(reg_count * 2);

    uint16_t idx = 7;
    for (uint16_t i = 0; i < reg_count; i++) {
        master->tx_buf[idx++] = (uint8_t)(data[i] >> 8);
        master->tx_buf[idx++] = (uint8_t)(data[i] & 0xFF);
    }

    uint16_t crc = MID_Modbus_CRC16(master->tx_buf, idx);
    master->tx_buf[idx++] = (uint8_t)(crc & 0xFF);
    master->tx_buf[idx++] = (uint8_t)(crc >> 8);

    master->state = MODBUS_STATE_WAIT_WRITE_RESP;
    HAL_UART_Transmit(master->huart, master->tx_buf, idx, 20);
    return true;
}

void MID_Modbus_Process_1ms(Modbus_Master_t *master)
{
    if (master == NULL || master->state == MODBUS_STATE_IDLE) return;

    master->timeout_cnt++;

    /* 读应答处理 */
    if (master->state == MODBUS_STATE_WAIT_READ_RESP) {
        uint16_t expected_len = 5 + master->expected_reg_cnt * 2;
        if (master->rx_count >= expected_len || master->rx_complete) {
            bool success = false;
            if (master->rx_count >= expected_len && master->rx_buf[0] == master->slave_addr && master->rx_buf[1] == 0x03) {
                uint16_t crc_calc = MID_Modbus_CRC16(master->rx_buf, expected_len - 2);
                uint16_t crc_recv = (uint16_t)master->rx_buf[expected_len - 2] | ((uint16_t)master->rx_buf[expected_len - 1] << 8);
                if (crc_calc == crc_recv) {
                    for (uint16_t i = 0; i < master->expected_reg_cnt; i++) {
                        master->temp_buf[i] = ((uint16_t)master->rx_buf[3 + i * 2] << 8) | master->rx_buf[4 + i * 2];
                    }
                    success = true;
                }
            }

            master->state = MODBUS_STATE_IDLE;
            if (master->read_cb != NULL) {
                master->read_cb(success ? master->temp_buf : NULL, success ? 1 : 0);
            }
            return;
        }

        if (master->timeout_cnt >= MODBUS_TIMEOUT_MS) {
            master->state = MODBUS_STATE_IDLE;
            if (master->read_cb != NULL) {
                master->read_cb(NULL, 0);
            }
        }
    }
    /* 写应答处理 */
    else if (master->state == MODBUS_STATE_WAIT_WRITE_RESP) {
        if (master->rx_count >= 8 || master->rx_complete) {
            bool success = false;
            if (master->rx_count >= 8 && master->rx_buf[0] == master->slave_addr && (master->rx_buf[1] == 0x06 || master->rx_buf[1] == 0x10)) {
                uint16_t crc_calc = MID_Modbus_CRC16(master->rx_buf, 6);
                uint16_t crc_recv = (uint16_t)master->rx_buf[6] | ((uint16_t)master->rx_buf[7] << 8);
                if (crc_calc == crc_recv) {
                    success = true;
                }
            } else if (master->rx_count >= 5 && (master->rx_buf[1] & 0x80)) {
                master->last_ex_code = master->rx_buf[2];
            }

            master->state = MODBUS_STATE_IDLE;
            if (master->write_cb != NULL) {
                master->write_cb(success ? 1 : 0);
            }
            return;
        }

        if (master->timeout_cnt >= MODBUS_TIMEOUT_MS) {
            master->state = MODBUS_STATE_IDLE;
            if (master->write_cb != NULL) {
                master->write_cb(0);
            }
        }
    }
}
