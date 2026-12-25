/**
  ******************************************************************************
  * @file    target_estimator.c
  * @brief   追従対象の位置推定（Gauss-Newton）。仕様は target_estimator.h を参照。
  ******************************************************************************
  */
#include "target_estimator.h"
#include "config.h"
#include <math.h>
#include <stddef.h>

/* センサの取り付け位置 x_i [mm]（台車中心から右が＋）。
 * 実機で左右が逆に推定されたため、番号0側を右（＋）にしている（2026-12-25）。
 * TODO(US-06): 図面から読んだ仮の値。実機で測って置き換える。 */
static const float s_sensor_x[US_SENSOR_NUM] = { 130.0f, 50.0f, -50.0f, -130.0f };

#define TE_MAX_ITER     4       /* 反復回数の上限 */
#define TE_CONV_MM      0.5f    /* |Δ| がこれ未満なら収束 */
#define TE_DET_MIN      1e-3f   /* ヤコビアンの行列式がこれ未満なら（2つの視線がほぼ平行で）解けない */

static float s_prev_x = 0.0f;
static float s_prev_y = 100.0f;     /* 初期値は追従距離 100mm */
static float s_init_y = 100.0f;

void TargetEst_Reset(float init_y_mm)
{
    s_init_y = init_y_mm;
    s_prev_x = 0.0f;
    s_prev_y = init_y_mm;
}

int TargetEst_AnyValid(const UsResult *us)
{
    for (int i = 0; i < US_SENSOR_NUM; i++)
    {
        if (us->dist_mm[i] >= 0.0f) return 1;
    }
    return 0;
}

int TargetEst_Update(const float dist_mm[US_SENSOR_NUM], const int no_resp[US_SENSOR_NUM], UsResult *out)
{
    if (dist_mm == NULL || no_resp == NULL || out == NULL) return -2;

    out->x_mm = 0.0f;
    out->y_mm = 0.0f;
    out->estimated = 0;

    /* 有効なセンサを選ぶ（応答あり、かつ 20〜CFG_DETECT_MAX_MM） */
    for (int i = 0; i < US_SENSOR_NUM; i++)
    {
        float d = dist_mm[i];
        int ok = (!no_resp[i]) && (d >= US_RANGE_MIN_MM) && (d <= CFG_DETECT_MAX_MM);
        out->dist_mm[i] = ok ? d : -1.0f;
    }

    /* 近い方から2個（Notion：センサは最大でも2個までしか反応しない想定） */
    int idx[2] = { -1, -1 };
    for (int i = 0; i < US_SENSOR_NUM; i++)
    {
        if (out->dist_mm[i] < 0.0f) continue;
        if (idx[0] < 0 || out->dist_mm[i] < out->dist_mm[idx[0]])      { idx[1] = idx[0]; idx[0] = i; }
        else if (idx[1] < 0 || out->dist_mm[i] < out->dist_mm[idx[1]]) { idx[1] = i; }
    }
    if (idx[1] < 0) return -1;      /* 有効が2個未満 */

    const float r1 = out->dist_mm[idx[0]], r2 = out->dist_mm[idx[1]];
    const float x1 = s_sensor_x[idx[0]],   x2 = s_sensor_x[idx[1]];

    /* 初期値は前回の推定値。Y は必ず正の側に置く（前後の鏡像のうち前側を選ぶ） */
    float X = s_prev_x;
    float Y = (s_prev_y > 1.0f) ? s_prev_y : s_init_y;

    int converged = 0;
    for (int it = 0; it < TE_MAX_ITER; it++)
    {
        float dx1 = X - x1, dx2 = X - x2;
        float d1 = sqrtf(dx1 * dx1 + Y * Y);
        float d2 = sqrtf(dx2 * dx2 + Y * Y);
        if (d1 < 1.0f || d2 < 1.0f) return -1;

        float f1 = r1 - d1, f2 = r2 - d2;
        float a1 = dx1 / d1, b1 = Y / d1;
        float a2 = dx2 / d2, b2 = Y / d2;
        float det = a1 * b2 - a2 * b1;
        if (fabsf(det) < TE_DET_MIN) return -1;

        float dX = (b2 * f1 - b1 * f2) / det;
        float dY = (-a2 * f1 + a1 * f2) / det;
        X += dX;
        Y += dY;
        if (fabsf(dX) < TE_CONV_MM && fabsf(dY) < TE_CONV_MM) { converged = 1; break; }
    }
    if (!converged || Y <= 0.0f) return -1;     /* 2つの円が交わらない場合などは収束しない */

    s_prev_x = X;
    s_prev_y = Y;
    out->x_mm = X;
    out->y_mm = Y;
    out->estimated = 1;
    return 0;
}
