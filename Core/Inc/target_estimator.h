/**
  ******************************************************************************
  * @file    target_estimator.h
  * @brief   追従対象の位置推定（非線形最小二乗法 / Gauss-Newton）
  *
  * 仕様: Notion「向き制御 機能モジュール表」の「位置推定」。
  * 本来は距離データ処理（Distance_Process）の中で行う処理。今は向き制御テスト（メニュー a）で
  * 使うため、独立したファイルにしてある（あとで距離データ処理へ移しやすいようにするため）。
  *
  * 座標: 台車の中心を原点とし、右を X、前を Y とする。センサは車体前面（y = 0）に並ぶ。
  * センサ番号: 0:外側左 1:内側左 2:内側右 3:外側右（ultrasonic.h と同じ）。
  ******************************************************************************
  */
#ifndef TARGET_ESTIMATOR_H
#define TARGET_ESTIMATOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ultrasonic.h"
#include "config.h"

/* 対象を検出したとみなす距離の上限 [mm]（見失い判定 300mm と同じ） */
#define TE_DETECT_MAX_MM    CFG_DETECT_MAX_MM

/* 位置推定の結果（Notion の UsResult） */
typedef struct
{
    float x_mm;                     /* 対象の横位置 X [mm]（＋：右） */
    float y_mm;                     /* 対象の前方位置 Y [mm] */
    int   estimated;                /* 1:推定成功 / 0:推定不可 */
    float dist_mm[US_SENSOR_NUM];   /* 各センサの距離 [mm]。無効（応答なし・範囲外）は -1 */
} UsResult;

/** 前回の推定値を捨てる（初期値 (0, init_y_mm) に戻す）。テスト開始時に呼ぶ。 */
void TargetEst_Reset(float init_y_mm);

/** 距離から対象の位置を推定する。
 *  有効（応答あり、かつ 20〜TE_DETECT_MAX_MM）なセンサを数え、近い方から2個を使う。
 *  0:推定成功 / -1:推定不可（有効が2個未満、収束しない、など。out->estimated=0） / -2:引数がNULL */
int TargetEst_Update(const float dist_mm[US_SENSOR_NUM], const int no_resp[US_SENSOR_NUM], UsResult *out);

/** 有効なセンサが1個でもあれば 1 */
int TargetEst_AnyValid(const UsResult *us);

#ifdef __cplusplus
}
#endif

#endif /* TARGET_ESTIMATOR_H */
