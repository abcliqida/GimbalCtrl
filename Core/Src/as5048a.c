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

static float gama2 = -0.002178920888105f;
static float gama3 = 0.011643390163082f;

float d_pitch = 0;
float d_roll = 0;


void as5048a_read_pitch(void) {
    uint16_t Tx = 0xFFFF;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_IT(&hspi1, (uint8_t*)&(Tx), (uint8_t*)&roll_rx, 1);
}

void as5048a_read_roll(void) {
    uint16_t Tx = 0xFFFF;
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_IT(&hspi3, (uint8_t*)&Tx, (uint8_t*)&pitch_rx, 1);
}

void as5048a_read_yaw(void) {
    uint16_t Tx = 0xFFFF;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_IT(&hspi4, (uint8_t*)&(Tx), (uint8_t*)&yaw_rx, 1);
}

void as5048a_data_process_pitch(void) {
    HAL_GPIO_WritePin(GPIOD,GPIO_PIN_0,GPIO_PIN_SET);
    pitch_chanel.angle_raw = pitch_rx & 0x3FFF;
    pitch_chanel.angle_elec = ((float)((pitch_chanel.angle_raw + 16384 - 8039)%2340))/2340.f*2*M_PI;
    // pitch_chanel.pos_fbk = ((float)pitch_raw)/16384.f*2*M_PI;

    float tmp = ((float)((pitch_chanel.angle_raw + 16384 - 10254)%16384))/16384.f*2*M_PI;
    if (tmp > M_PI) {
        tmp = tmp - 2*M_PI;
    }

    tmp = fmodf(tmp + gama3,2*M_PI);
    if (tmp > M_PI) {
        tmp = tmp - 2*M_PI;
    }

    pitch_chanel.angle_mech = tmp;

    static int cnt = 0;
    cnt = (cnt + 1)%10;
    static float angle_prev = 0;
    if (cnt == 0) {
        float delta_angle_mech = pitch_chanel.angle_mech - angle_prev;
        if (delta_angle_mech > 0.8*2*M_PI)
            delta_angle_mech = delta_angle_mech - 2.f*(float)M_PI;
        else if (delta_angle_mech < -0.8*2*M_PI)
            delta_angle_mech = delta_angle_mech + 2.f*(float)M_PI;
        d_pitch = (delta_angle_mech)/0.0005f;
        angle_prev = pitch_chanel.angle_mech;
    }
}

void as5048a_data_process_roll(void) {
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_SET);
    roll_chanel.angle_raw = roll_rx & 0x3FFF;
    roll_chanel.angle_elec = ((float)((roll_chanel.angle_raw + 16384 - 4007)%2340))/2340.f*2*M_PI;

    float tmp = ((float)((roll_chanel.angle_raw + 16384 - 3174)%16384))/16384.f*2*M_PI;
    if (tmp > M_PI) {
        tmp = tmp - 2*M_PI;
    }

    tmp = fmodf(tmp + gama2,2*M_PI);
    if (tmp > M_PI) {
        tmp = tmp - 2*M_PI;
    }

    roll_chanel.angle_mech = tmp;

    static int cnt = 0;
    cnt = (cnt + 1)%10;
    static float angle_prev = 0;
    if (cnt == 0) {
        float delta_angle_mech = roll_chanel.angle_mech - angle_prev;
        if (delta_angle_mech > 0.8*2*M_PI)
            delta_angle_mech = delta_angle_mech - 2.f*(float)M_PI;
        else if (delta_angle_mech < -0.8*2*M_PI)
            delta_angle_mech = delta_angle_mech + 2.f*(float)M_PI;
        d_roll = (delta_angle_mech)/0.0005f;
        angle_prev = roll_chanel.angle_mech;
    }
}

void as5048a_data_process_yaw(void) {
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_4,GPIO_PIN_SET);
    yaw_chanel.angle_raw = yaw_rx & 0x3FFF;
    yaw_chanel.angle_elec = ((float)((yaw_chanel.angle_raw + 16384 - 2645)%2340))/2340.f*2*M_PI;

    float tmp = ((float)((yaw_chanel.angle_raw - 9834 + 16384)%16384))/16384.f*2*M_PI;
    if (tmp > M_PI) {
        tmp = tmp - 2*M_PI;
    }
    yaw_chanel.angle_mech = tmp;
}

