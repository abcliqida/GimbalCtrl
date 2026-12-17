//
// Created by unimage on 2026/9/10.
//

#include "user_uart.h"
#include "gpio.h"
#include "string.h"
#include "gimbal_ctrl.h"
#include "usart.h"

uint8_t uart5_rx_buf[UART5_RX_BUF_LEN] = {};
uint8_t uart5_tx_buf[UART5_TX_BUF_LEN] = {};
int16_t pixel_x = 0;
int16_t pixel_y = 0;
uint32_t uart_cnt = 0;

void uart_data_process(void) {
    if (uart5_rx_buf[0] == 0xAA && uart5_rx_buf[1] == 0x55) {
        uart_cnt = 0;
        pixel_x = (int16_t)(uart5_rx_buf[3] << 8 | uart5_rx_buf[2]);
        pixel_y = (int16_t)(uart5_rx_buf[5] << 8 | uart5_rx_buf[4]);
    }
}

void uart_data_send(void) {
    uart5_tx_buf[0] = 0xAA;
    uart5_tx_buf[1] = 0x55;
    memcpy(&(uart5_tx_buf[2]),&(q[0]),4);
    memcpy(&(uart5_tx_buf[6]),&(q[1]),4);
    memcpy(&(uart5_tx_buf[10]),&(q[2]),4);
    memcpy(&(uart5_tx_buf[14]),&(q[3]),4);
    HAL_UART_Transmit_IT(&huart5, uart5_tx_buf,18);
}