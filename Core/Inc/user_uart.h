//
// Created by unimage on 2026/9/10.
//

#ifndef GIMBALCTRL_UART_CMD_H
#define GIMBALCTRL_UART_CMD_H

#include "stdint.h"
#include "motor_ctrl.h"

#define UART5_RX_BUF_LEN    300
#define UART5_TX_BUF_LEN    500

extern uint8_t uart5_rx_buf[UART5_RX_BUF_LEN];
extern uint8_t uart5_tx_buf[UART5_TX_BUF_LEN];
extern int16_t pixel_x;
extern int16_t pixel_y;
extern uint32_t uart_cnt;

void uart_data_process(void);
void uart_data_send(void);

#endif //GIMBALCTRL_UART_CMD_H
