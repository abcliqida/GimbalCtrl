//
// Created by unimage on 2026/9/10.
//

#ifndef GIMBALCTRL_UART_CMD_H
#define GIMBALCTRL_UART_CMD_H

#include "stdint.h"

#define UART5_RX_BUF_LEN    50

extern uint8_t uart5_rx_buf[UART5_RX_BUF_LEN] __attribute__((section(".dma_buffer")));
extern int16_t pixel_x;
extern int16_t pixel_y;
extern uint32_t uart_cnt;

void uart_data_process(void);

#endif //GIMBALCTRL_UART_CMD_H
