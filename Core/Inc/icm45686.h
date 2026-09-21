//
// Created by unimage on 2026/9/10.
//

#ifndef GIMBALCTRL_ICM45686_H
#define GIMBALCTRL_ICM45686_H

#include "stdint.h"

void ICM45686_read_data(void);
uint8_t ICM45686_Init(void);
void ICM45686_data_process(void);

#endif //GIMBALCTRL_ICM45686_H
