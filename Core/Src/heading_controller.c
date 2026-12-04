/**
  ******************************************************************************
  * @file    heading_controller.c
  * @brief   向き制御（向き P 制御）。仕様は heading_controller.h を参照。
  ******************************************************************************
  */
#include "heading_controller.h"
#include <math.h>
#include <stddef.h>

int Heading_Angle(const UsResult *us, const HeadParam *param, float *theta)
{
    if (us == NULL || param == NULL || theta == NULL) return -1;

    if (us->estimated)
    {
        *theta = atan2f(us->x_mm, us->y_mm);
        return 0;
    }

    /* 推定できないとき：検出した側に大きくずれていると判断する（左側＝0・1、右側＝2・3） */
    int left  = (us->dist_mm[0] >= 0.0f) || (us->dist_mm[1] >= 0.0f);
    int right = (us->dist_mm[2] >= 0.0f) || (us->dist_mm[3] >= 0.0f);
    if (left && !right)      *theta = -param->theta_max;
    else if (right && !left) *theta =  param->theta_max;
    else                     *theta = 0.0f;
    return 0;
}

int Heading_Control(float theta, float base, int enable, const HeadParam *param, HeadOut *out)
{
    if (param == NULL || out == NULL) return -1;
    if (param->dead_rad < 0.0f || param->k_theta < 0.0f || param->diff_max < 0.0f) return -3;

    if (!enable)
    {
        out->left  = 0.0f;
        out->right = 0.0f;
        return 0;
    }

    float diff = 0.0f;
    if (fabsf(theta) > param->dead_rad)
    {
        diff = param->k_theta * theta;
        if (diff >  param->diff_max) diff =  param->diff_max;
        if (diff < -param->diff_max) diff = -param->diff_max;
    }
    out->left  = base + diff;
    out->right = base - diff;
    return 0;
}
