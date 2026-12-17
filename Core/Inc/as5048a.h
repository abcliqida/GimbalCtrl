//
// Created by unimage on 2026/9/10.
//

#ifndef GIMBALCTRL_AS5048A_H
#define GIMBALCTRL_AS5048A_H

extern float d_pitch;
extern float d_roll;

void as5048a_read_pitch(void);
void as5048a_read_roll(void);
void as5048a_read_yaw(void);
void as5048a_data_process_pitch(void);
void as5048a_data_process_roll(void);
void as5048a_data_process_yaw(void);

#endif //GIMBALCTRL_AS5048A_H
