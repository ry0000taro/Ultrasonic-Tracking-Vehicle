/**
  ******************************************************************************
  * @file    position_controller.c
  * @brief   位置制御器（Issue #31 / 親 #3）。P 制御と PID 制御。
  ******************************************************************************
  */
#include "position_controller.h"

static float absf(float x) { return x < 0.0f ? -x : x; }

void PosCtrl_InitPID(PosCtrl *c, float kp, float ki, float kd,
                     float integ_max, float integ_zone, float d_tau)
{
    c->kp         = kp;
    c->ki         = ki;
    c->kd         = kd;
    c->integ_max  = integ_max;
    c->integ_zone = integ_zone;
    c->d_tau      = d_tau;
    PosCtrl_Reset(c);
}

void PosCtrl_Init(PosCtrl *c, float kp)
{
    PosCtrl_InitPID(c, kp, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f);
}

void PosCtrl_Reset(PosCtrl *c)
{
    c->integ      = 0.0f;
    c->prev_error = 0.0f;
    c->d_filt     = 0.0f;
    c->has_prev   = 0U;
}

float PosCtrl_Update(PosCtrl *c, float error)
{
    return c->kp * error;
}

float PosCtrl_UpdatePID(PosCtrl *c, float error, float dt)
{
    /* 積分：目標の近く（integ_zone 以内）だけためる。ki × integ が ±integ_max を超えないように止める */
    if (c->ki > 0.0f && (c->integ_zone <= 0.0f || absf(error) <= c->integ_zone))
    {
        c->integ += error * dt;

        float limit = c->integ_max / c->ki;
        if (c->integ >  limit) c->integ =  limit;
        if (c->integ < -limit) c->integ = -limit;
    }

    /* 微分：偏差の変化率を 1 次ローパスでなまらせる。1 回目は前回の偏差がないので 0 */
    if (c->has_prev && dt > 0.0f)
    {
        float d     = (error - c->prev_error) / dt;
        float alpha = dt / (c->d_tau + dt);
        c->d_filt  += alpha * (d - c->d_filt);
    }
    c->prev_error = error;
    c->has_prev   = 1U;

    return c->kp * error + c->ki * c->integ + c->kd * c->d_filt;
}
