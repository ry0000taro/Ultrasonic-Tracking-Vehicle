/**
  ******************************************************************************
  * @file    follow_controller.c
  * @brief   追従制御（位置P）と、障害物の速度上限（Issue #48）
  ******************************************************************************
  */
#include "follow_controller.h"
#include "position_controller.h"
#include "config.h"
#include <stddef.h>

/* センサ番号 0:外側左 1:内側左 2:内側右 3:外側右（ultrasonic.h） */
#define INNER_LEFT   1
#define INNER_RIGHT  2

int Follow_Control(const UsResult *us, uint8_t enable, float speed_limit, const FollowParam *param, FollowOut *out)
{
    if (us == NULL || param == NULL || out == NULL) return -1;

    out->v_ref   = 0.0f;
    out->arrived = 0U;

    if (param->deadband_mm < 0.0f || param->kp < 0.0f || param->vmax < 0.0f) return -3;
    if (!enable) return 0;                         /* 許可されていない（停止中・障害物停止）：出力 0 */
    if (!us->estimated) return -2;                 /* 現在距離なし：出力 0 */

    float e = us->y_mm - param->target_mm;         /* 遠いと正（前へ進む） */
    if (e <= param->deadband_mm && e >= -param->deadband_mm) {
        out->arrived = 1U;                         /* 不感帯：止まる */
        return 0;
    }

    PosCtrl pc;
    PosCtrl_Init(&pc, param->kp);
    float v = PosCtrl_Update(&pc, e);

    float limit = param->vmax;
    if (speed_limit < limit) limit = speed_limit;
    if (v > limit) v = limit;
    if (v < 0.0f)  v = 0.0f;                       /* 後退しない（近すぎるときは 0） */
    out->v_ref = v;
    return 0;
}

float Follow_SpeedLimit(const float dist_mm[US_SENSOR_NUM], const int no_resp[US_SENSOR_NUM])
{
    const int inner[2] = { INNER_LEFT, INNER_RIGHT };
    float near_mm = 1.0e9f;
    int   any = 0;

    for (int k = 0; k < 2; k++) {
        int   i = inner[k];
        float d = dist_mm[i];
        if (!no_resp[i] && d >= US_RANGE_MIN_MM && d <= US_RANGE_MAX_MM) {
            any = 1;
            if (d < near_mm) near_mm = d;
        }
    }
    if (!any) return CFG_SPEED_MAX_MMPS;

    float v = CFG_OBSTACLE_SLOPE * (near_mm - CFG_OBSTACLE_STOP_MM);
    if (v < 0.0f)               v = 0.0f;
    if (v > CFG_SPEED_MAX_MMPS) v = CFG_SPEED_MAX_MMPS;
    return v;
}
