//
// Created by unimage on 2026/9/11.
//

#include "state_machine.h"

#include "motor_ctrl.h"

#include "user_uart.h"

void state_machine(void) {
    uint32_t cnt_max = 10000;
    if (uart_cnt < cnt_max) {
        uart_cnt = uart_cnt + 1;
        pitch_chanel.ctrl_mode = spd_mode;
        pitch_chanel.spd_cmd_ext = ((float)pixel_y)*0.01f;

        roll_chanel.ctrl_mode = spd_mode;
        roll_chanel.spd_cmd_ext = -((float)pixel_x)*0.01f;
    }else {
        pitch_chanel.ctrl_mode = pos_mode;
        pitch_chanel.pos_cmd = 0.f;

        roll_chanel.ctrl_mode = pos_mode;
        roll_chanel.pos_cmd = 0.f;
    }
}