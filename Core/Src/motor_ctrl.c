//
// Created by unimage on 2026/9/10.
//

#include "motor_ctrl.h"
#include "user_uart.h"
#include "string.h"
#include "usart.h"

#define SQRT_3                        1.732051f
#define TS_50US                      0.00005f

float vdc_fbk = 12;


motor_ctrl_handler_t pitch_chanel = {};
motor_ctrl_handler_t roll_chanel = {};
motor_ctrl_handler_t yaw_chanel = {};

void trans_2rto2s(Var2r_t* pVar2r,Var2s_t* pVar2s,float angle_elec)
{
    float cos_theta = cosf(angle_elec);
    float sin_theta = sinf(angle_elec);
    pVar2s->alpha = cos_theta*(pVar2r->d) - sin_theta*(pVar2r->q);
    pVar2s->beta = sin_theta*(pVar2r->d) + cos_theta*(pVar2r->q);
}

void trans_2sto3s(Var2s_t* pVar2s,Var3s_t* pVar3s)
{
    pVar3s->A = pVar2s->alpha;
    pVar3s->B = -0.5f*(pVar2s->alpha) + 0.5f*SQRT_3*(pVar2s->beta);
    pVar3s->C = -0.5f*(pVar2s->alpha) - 0.5f*SQRT_3*(pVar2s->beta);
}


void svpwm2(TIM_HandleTypeDef* htim,Var2s_t* pVolt2s,Var3s_t* pVolt3s)
{
  Var2s_t Volt2s_Scaled;
  Volt2s_Scaled.alpha = pVolt2s->alpha/(vdc_fbk/SQRT_3);
  Volt2s_Scaled.beta = pVolt2s->beta/(vdc_fbk/SQRT_3);
  trans_2sto3s(&Volt2s_Scaled,pVolt3s);
  float mid = 0.0f;
  if(pVolt3s->A > pVolt3s->B)
  {
    if(pVolt3s->B > pVolt3s->C)
    {
      mid = pVolt3s->B;
    }
    else if(pVolt3s->A > pVolt3s->C)
    {
      mid = pVolt3s->C;
    }
    else
    {
      mid = pVolt3s->A;
    }
  }
  else
  {
    if (pVolt3s->A > pVolt3s->C)
    {
      mid = pVolt3s->A;
    }
    else if(pVolt3s->B > pVolt3s->C)
    {
      mid = pVolt3s->C;
    }
    else
    {
      mid = pVolt3s->B;
    }
  }
  float DutyA = (pVolt3s->A+mid*0.5f)*0.57735f+0.5f;
  float DutyB = (pVolt3s->B+mid*0.5f)*0.57735f+0.5f;
  float DutyC = (pVolt3s->C+mid*0.5f)*0.57735f+0.5f;
  DutyA = DutyA>1 ? 1 : (DutyA<0 ? 0: DutyA);
  DutyB = DutyB>1 ? 1 : (DutyB<0 ? 0: DutyB);
  DutyC = DutyC>1 ? 1 : (DutyC<0 ? 0: DutyC);


  uint32_t CompareA = ((uint32_t)((1-DutyA)*6000.0f))%6000;
  uint32_t CompareB = ((uint32_t)((1-DutyB)*6000.0f))%6000;
  uint32_t CompareC = ((uint32_t)((1-DutyC)*6000.0f))%6000;

  if(CompareA == 0)
    CompareA = 1;
  if(CompareB == 0)
    CompareB = 1;
  if(CompareC == 0)
    CompareC = 1;

  if(htim->Instance == TIM1)
  {
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_1,CompareA);
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_2,CompareB);
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_3,CompareC);
  }
  if(htim->Instance == TIM8)
  {
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_2,CompareA);
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_3,CompareB);
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_4,CompareC);
  }
  if(htim->Instance == TIM2)
  {
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_1,CompareA);
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_2,CompareB);
    __HAL_TIM_SetCompare(htim,TIM_CHANNEL_3,CompareC);
  }
}

void asc(TIM_HandleTypeDef* htim)
{
    if(htim->Instance == TIM1)
    {
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_1,1);
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_2,1);
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_3,1);
    }
    if(htim->Instance == TIM8)
    {
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_2,1);
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_3,1);
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_4,1);
    }
    if(htim->Instance == TIM2)
    {
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_1,1);
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_2,1);
        __HAL_TIM_SetCompare(htim,TIM_CHANNEL_3,1);
    }
}

void motor_ctrl(motor_ctrl_handler_t* h) {
    // if (h == &yaw_chanel) {
    //     static float t = 0;
    //     t = t + TS_100US;
    //     float FreqInit = 3.f;
    //     float Mag = 0.6f;
    //     float FreqSlope = 0.2f;
    //     float Signal =0.0f + Mag*sinf(2*M_PI*(FreqInit* expf(FreqSlope*t))*t);
    //     h->curr_2r_cmd_ext.q = Signal;
    //
    //     static uint32_t i = 0;
    //     static uint32_t j = 0;
    //     uart5_tx_buf[i][0] = 0xAA;
    //     uart5_tx_buf[i][1] = 0x55;
    //     memcpy(&(uart5_tx_buf[i][2+j*4]),&Signal,4);
    //     memcpy(&(uart5_tx_buf[i][2+j*4+4]),&(h->spd_fbk),4);
    //     j = (j+2)%100;
    //     if (j == 0) {
    //         HAL_UART_Transmit_IT(&huart5, &(uart5_tx_buf[i][0]),402);
    //         i = (i+1)%2;
    //     }
    // }
    switch (h->ctrl_mode) {
        case pos_mode:
                h->spd_cmd = h->kp_pos*(h->pos_cmd - h->pos_fbk);
        case spd_mode:
            if (h->ctrl_mode == spd_mode) {
                h->spd_cmd = h->spd_cmd_ext;
            }
            h->spd_cmd = fmaxf(fminf(h->spd_cmd,M_PI/2),-M_PI/2);
            h->curr_2r_cmd.d = 0;
            float spd_err = h->spd_cmd - h->spd_fbk;
            h->spd_err_intg = h->spd_err_intg + spd_err*TS_50US;
            h->curr_2r_cmd.q = h->kp_spd*spd_err + h->ki_spd*h->spd_err_intg;
        case curr_mode:
            if (h->ctrl_mode == curr_mode) {
                h->curr_2r_cmd.d = h->curr_2r_cmd_ext.d;
                h->curr_2r_cmd.q = h->curr_2r_cmd_ext.q;
            }
            h->volt_2r_cmd.d = h->Rs*h->curr_2r_cmd.d;
            h->volt_2r_cmd.q = h->Rs*h->curr_2r_cmd.q;
            h->volt_2r_cmd.q = fmaxf(fminf(h->volt_2r_cmd.q,vdc_fbk/SQRT_3),-vdc_fbk/SQRT_3);
            trans_2rto2s(&(h->volt_2r_cmd),&(h->volt_2s_cmd),h->angle_elec);
        case volt_mode:
            if (h->ctrl_mode == volt_mode) {
                h->volt_2s_cmd.alpha = h->volt_2s_cmd_ext.alpha;
                h->volt_2s_cmd.beta = h->volt_2s_cmd_ext.beta;
            }
            svpwm2(h->htim,&(h->volt_2s_cmd),&(h->volt_3s_cmd));
            break;
        case asc_mode:
            asc(h->htim);
            break;
    }
}

void motor_ctrl_init(void) {
    // 俯仰通道
    pitch_chanel.ctrl_mode = curr_mode;
    // pitch_chanel.volt_2s_cmd_ext.alpha = 6.9f;
    // pitch_chanel.volt_2s_cmd_ext.beta = 0;
    pitch_chanel.spd_cmd_ext = 0;
    pitch_chanel.htim = &(htim1);
    pitch_chanel.Rs = 3.76f;
    pitch_chanel.kp_spd = 0.06462f*1.2f;
    pitch_chanel.ki_spd = 1.57f*1.5f;
    pitch_chanel.kp_pos = 5.f;
    pitch_chanel.spd_err_intg = 0.f;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET);

    // 滚转通道
    roll_chanel.ctrl_mode = curr_mode;
    roll_chanel.htim = &(htim2);
    roll_chanel.Rs = 3.76f;
    roll_chanel.kp_spd = 0.09223f*1.2f;
    roll_chanel.ki_spd = 0.6771f*1.2f;
    roll_chanel.kp_pos = 5.f;
    roll_chanel.spd_err_intg = 0.f;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);

    yaw_chanel.ctrl_mode = curr_mode;
    yaw_chanel.spd_cmd_ext = 0;
    yaw_chanel.htim = &(htim8);
    yaw_chanel.Rs = 3.76f;
    yaw_chanel.kp_spd = 0.3367f*0.5f;
    yaw_chanel.ki_spd = 3.899f*0.5f;
    yaw_chanel.spd_err_intg = 0.f;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
}

