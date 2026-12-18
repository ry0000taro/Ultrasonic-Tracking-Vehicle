/**
  ******************************************************************************
  * @file    position_controller.c
  * @brief   位置制御器（Issue #31 / 親 #3）。P 制御、PosCtrl_SetI で PI 制御、PosCtrl_SetD で PID 制御。
  ******************************************************************************
  */
#include "position_controller.h"

void PosCtrl_Init(PosCtrl *c, float kp)
{
    c->kp = kp;
    c->ki = 0.0f;
    c->dt_s = 0.0f;
    c->i_max = 0.0f;
    c->kd = 0.0f;
    PosCtrl_Reset(c);
}

void PosCtrl_SetI(PosCtrl *c, float ki, float dt_s, float i_max)
{
    c->ki = ki;
    c->dt_s = dt_s;
    c->i_max = i_max;
    PosCtrl_Reset(c);
}

void PosCtrl_SetD(PosCtrl *c, float kd, float dt_s)
{
    c->kd = kd;
    c->dt_s = dt_s;
    PosCtrl_Reset(c);
}

void PosCtrl_Reset(PosCtrl *c)
{
    c->i_term = 0.0f;
    c->e_prev = 0.0f;
    c->e_valid = 0;
}

float PosCtrl_Update(PosCtrl *c, float error)
{
    if (c->ki > 0.0f)
    {
        c->i_term += c->ki * error * c->dt_s;
        if (c->i_term > c->i_max) c->i_term = c->i_max;     /* アンチワインドアップ（上限で止める） */
        if (c->i_term < 0.0f)     c->i_term = 0.0f;         /* 後退しないので、積分で負の出力を作らない */
    }
    float d_term = 0.0f;
    if (c->kd > 0.0f && c->dt_s > 0.0f && c->e_valid)
        d_term = c->kd * (error - c->e_prev) / c->dt_s;     /* 偏差が減っている間は負（ブレーキ） */
    c->e_prev = error;
    c->e_valid = 1;
    return c->kp * error + c->i_term + d_term;
}
