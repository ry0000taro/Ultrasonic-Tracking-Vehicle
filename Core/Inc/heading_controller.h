/**
  ******************************************************************************
  * @file    heading_controller.h
  * @brief   向き制御（向き P 制御）
  *
  * 仕様: Notion「向き制御 機能モジュール表」の関数仕様表（2026-10-26 方針A）。
  * 追従対象が左右にずれたとき、左右の車輪に速度差をつけて対象の方へ向きを変える。
  *   θ ＝ atan2(X, Y)（＋：右にずれ、−：左にずれ）
  *   速度差 ＝ k_theta × θ（±diff_max。|θ| ≤ dead_rad なら 0）
  *   左 ＝ base ＋ 差、右 ＝ base − 差
  *
  * 単位は呼び出し側が決める（速度モードなら base・出力とも [mm/s]、k_theta は [mm/s / rad]）。
  * 出力の下限（後退の禁止など）はここでは扱わず、呼び出し側が行う。内部の記憶（static）は持たない。
  ******************************************************************************
  */
#ifndef HEADING_CONTROLLER_H
#define HEADING_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "target_estimator.h"

typedef struct
{
    float dead_rad;     /* 不感帯 [rad]。|θ| がこれ以下なら速度差 0 */
    float k_theta;      /* 向きの比例ゲイン（出力の単位 / rad） */
    float diff_max;     /* 速度差の上限（出力の単位） */
    float theta_max;    /* 位置を推定できないとき、片側だけ検出していたら使う θ [rad] */
} HeadParam;

typedef struct
{
    float left;
    float right;
} HeadOut;

/** 位置推定の結果から向きの誤差 θ [rad] を求める。
 *  us->estimated が 1 なら atan2(x, y)。0 のとき（案・TBD）は、左側（センサ0・1）だけ有効なら −theta_max、
 *  右側（2・3）だけ有効なら ＋theta_max、それ以外は 0。
 *  0:成功 / -1:引数がNULL */
int Heading_Angle(const UsResult *us, const HeadParam *param, float *theta);

/** θ と前後の基準 base から、左右の出力を求める。
 *  enable が 0 なら left = right = 0。
 *  0:成功 / -1:引数がNULL / -3:設定値が不正（不感帯・ゲイン・上限が負） */
int Heading_Control(float theta, float base, int enable, const HeadParam *param, HeadOut *out);

#ifdef __cplusplus
}
#endif

#endif /* HEADING_CONTROLLER_H */
