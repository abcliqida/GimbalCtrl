//
// Created by unimage on 2026/9/10.
//

#ifndef GIMBALCTRL_MOTOR_CTRL_H
#define GIMBALCTRL_MOTOR_CTRL_H

#include "tim.h"

typedef struct{
    float A;
    float B;
    float C;
}Var3s_t;

typedef struct{
    float alpha;
    float beta;
}Var2s_t;

typedef struct{
    float d;
    float q;
}Var2r_t;

typedef enum {
    pos_mode = 4,
    spd_mode = 3,
    curr_mode = 2,
    volt_mode = 1,
    asc_mode = 0,
}ctrl_mode_e;

typedef struct {
    uint32_t angle_raw;
    Var2r_t curr_2r_cmd;
    Var2r_t curr_2r_cmd_ext;
    Var2r_t volt_2r_cmd;
    Var2s_t volt_2s_cmd;
    Var2s_t volt_2s_cmd_ext;
    Var3s_t volt_3s_cmd;
    float pos_cmd;
    float pos_fbk;
    float spd_cmd;
    float spd_cmd_ext;
    float spd_fbk;
    float kp_pos;
    float kp_spd;
    float ki_spd;
    float Rs;
    float angle_elec;
    float angle_mech;
    float spd_err_intg;
    ctrl_mode_e ctrl_mode;
    TIM_HandleTypeDef* htim;
}motor_ctrl_handler_t;

extern motor_ctrl_handler_t pitch_chanel;
extern motor_ctrl_handler_t roll_chanel;
extern motor_ctrl_handler_t yaw_chanel;

void motor_ctrl(motor_ctrl_handler_t* h);
void motor_ctrl_init(void);

#endif //GIMBALCTRL_MOTOR_CTRL_H
