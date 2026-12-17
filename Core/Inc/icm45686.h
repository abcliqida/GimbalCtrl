//
// Created by unimage on 2026/9/10.
//

#ifndef GIMBALCTRL_ICM45686_H
#define GIMBALCTRL_ICM45686_H

#include "stdint.h"

extern float accel_x;
extern float accel_y;
extern float accel_z;
extern float gyro_x;
extern float gyro_y;
extern float gyro_z;
extern float gyro_x_bias;
extern float gyro_y_bias;
extern float gyro_z_bias;

void ICM45686_read_data(void);
uint8_t ICM45686_Init(void);
void ICM45686_data_process(void);

#endif //GIMBALCTRL_ICM45686_H
