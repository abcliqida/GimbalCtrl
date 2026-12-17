//
// Created by unimage on 2026/9/10.
//

#include "user_callbacks.h"

#include "as5048a.h"
#include "tim.h"
#include "spi.h"
#include "icm45686.h"
#include "motor_ctrl.h"
#include "usart.h"
#include "user_uart.h"
#include "gimbal_ctrl.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        if((htim->Instance->CR1 & TIM_CR1_DIR) == 0) {
            as5048a_read_pitch();
            as5048a_read_roll();
            as5048a_read_yaw();
            ICM45686_read_data();

            motor_ctrl(&pitch_chanel);
        }
    }

    if(htim->Instance == TIM8)
    {
        if((htim->Instance->CR1 & TIM_CR1_DIR) == 0)
        {
            motor_ctrl(&roll_chanel);
        }
    }

    if (htim->Instance == TIM2) {
        if((htim->Instance->CR1 & TIM_CR1_DIR) == 0) {
            motor_ctrl(&yaw_chanel);
        }
    }

    if (htim->Instance == TIM6) {
        mahony();
        att_ctrl();
        static uint16_t cnt = 0;
        cnt = (cnt+1)%30;
        if (cnt == 0) {
            uart_data_send();
        }
    }
}



void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1) {
        as5048a_data_process_pitch();
    }

    if (hspi->Instance == SPI3) {
        as5048a_data_process_roll();
    }

    if (hspi->Instance == SPI4) {
        as5048a_data_process_yaw();
    }

    if (hspi->Instance == SPI6) {
        ICM45686_data_process();
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == UART5) {
        uart_data_process();
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5,uart5_rx_buf,UART5_RX_BUF_LEN);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == UART5)
    {
        uint32_t err = HAL_UART_GetError(huart);

        HAL_UART_DMAStop(huart);
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);

        // 复位 HAL 库内部的串口状态（非常重要！否则库会一直认为串口处于 BUSY 状态）
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        huart->gState = HAL_UART_STATE_READY;
        huart->RxState = HAL_UART_STATE_READY;

        // 重新开启 DMA 接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5,uart5_rx_buf,UART5_RX_BUF_LEN);
    }
}