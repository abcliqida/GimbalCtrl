//
// Created by unimage on 2026/9/10.
//

#include "as5048a.h"
#include "gpio.h"
#include "spi.h"
#include "motor_ctrl.h"

static uint16_t pitch_rx = 0;
static uint16_t roll_rx = 0;
static uint16_t yaw_rx = 0;

void as5048a_read_pitch(void) {
    uint16_t Tx = 0xFFFF;
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_IT(&hspi3, (uint8_t*)&Tx, (uint8_t*)&pitch_rx, 1);
}

void as5048a_read_roll(void) {
    uint16_t Tx = 0xFFFF;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_IT(&hspi1, (uint8_t*)&(Tx), (uint8_t*)&roll_rx, 1);
}

void as5048a_read_yaw(void) {
    uint16_t Tx = 0xFFFF;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_IT(&hspi4, (uint8_t*)&(Tx), (uint8_t*)&yaw_rx, 1);
}

void as5048a_data_process_pitch(void) {
    HAL_GPIO_WritePin(GPIOD,GPIO_PIN_0,GPIO_PIN_SET);
    uint16_t pitch_raw = pitch_rx & 0x3FFF;
    pitch_chanel.angle_mech = pitch_raw;
    pitch_chanel.angle_elec = ((float)((pitch_raw + 16384 - 9873)%2340))/2340.f*2*M_PI;
    // pitch_chanel.pos_fbk = ((float)pitch_raw)/16384.f*2*M_PI;

    float tmp = ((float)((pitch_raw - 1684 + 16384)%16384))/16384.f*2*M_PI;
    if (tmp > M_PI) {
        tmp = tmp - 2*M_PI;
    }
    pitch_chanel.pos_fbk = tmp;
}

void as5048a_data_process_roll(void) {
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_SET);
    uint16_t roll_raw = roll_rx & 0x3FFF;
    roll_chanel.angle_mech = roll_raw;
    roll_chanel.angle_elec = ((float)((roll_raw + 16384 - 1710)%2340))/2340.f*2*M_PI;

    float tmp = ((float)((roll_raw - 9834 + 16384)%16384))/16384.f*2*M_PI;
    if (tmp > M_PI) {
        tmp = tmp - 2*M_PI;
    }
    roll_chanel.pos_fbk = tmp;
}

void as5048a_data_process_yaw(void) {
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_4,GPIO_PIN_SET);
    uint16_t yaw_raw = yaw_rx & 0x3FFF;
    yaw_chanel.angle_mech = yaw_raw;
    yaw_chanel.angle_elec = ((float)((yaw_raw + 16384 - 2645)%2340))/2340.f*2*M_PI;
}