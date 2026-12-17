//
// Created by unimage on 2026/9/21.
//

#ifndef GIMBALCTRL_MAHONY_H
#define GIMBALCTRL_MAHONY_H

#ifdef __cplusplus
extern "C" {
#endif

void mahony(void);
void att_ctrl(void);
extern float q[4];
extern float for_test[3];

#ifdef __cplusplus
}
#endif


#endif //GIMBALCTRL_MAHONY_H
