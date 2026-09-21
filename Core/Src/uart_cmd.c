//
// Created by unimage on 2026/9/10.
//

#include "uart_cmd.h"
#include "gpio.h"

uint8_t uart5_rx_buf[UART5_RX_BUF_LEN] __attribute__((section(".dma_buffer")))  = {};
int16_t pixel_x = 0;
int16_t pixel_y = 0;
uint32_t uart_cnt = 0;

void uart_data_process(void) {
    if (uart5_rx_buf[0] == 0xAA && uart5_rx_buf[1] == 0x55) {
        uart_cnt = 0;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_0);
        pixel_x = (int16_t)(uart5_rx_buf[3] << 8 | uart5_rx_buf[2]);
        pixel_y = (int16_t)(uart5_rx_buf[5] << 8 | uart5_rx_buf[4]);
    }
}