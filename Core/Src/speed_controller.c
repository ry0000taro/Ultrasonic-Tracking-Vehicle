/**
  ******************************************************************************
  * @file    speed_controller.c
  * @brief   速度制御器（Issue #33 / 親 #5）。速度PID制御。
  ******************************************************************************
  */
#include "speed_controller.h"

void SpeedCtrl_Init(SpeedCtrl *c, float kp, float ki, float kd, float integ_max, float d_tau)
{
    c->kp        = kp;
    c->ki        = ki;
    c->kd        = kd;
    c->integ_max = integ_max;
    c->d_tau     = d_tau;
    SpeedCtrl_Reset(c);
}

void SpeedCtrl_Reset(SpeedCtrl *c)
{
    c->integ      = 0.0f;
    c->prev_error = 0.0f;
    c->d_filt     = 0.0f;
    c->has_prev   = 0U;
}

float SpeedCtrl_Update(SpeedCtrl *c, float error, float dt)
{
    c->integ += error * dt;

    /* 積分項（ki × integ）が ±integ_max を超えないように、積分値を止める（アンチワインドアップ） */
    if (c->ki > 0.0f)
    {
        float limit = c->integ_max / c->ki;
        if (c->integ >  limit) c->integ =  limit;
        if (c->integ < -limit) c->integ = -limit;
    }

    /* 微分項：偏差の変化率を 1 次ローパスでなまらせる（エンコーダの量子化ノイズで暴れないように）。
     * 開始直後の 1 回目は前回の偏差がないので 0（始動で微分が跳ねない） */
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
