/**
  ******************************************************************************
  * @file    follow_controller.h
  * @brief   追従制御（位置制御モード「位置・速度制御」の位置P。Issue #48、SOFT-03、SOFT-05）
  *
  * 仕様: Notion「位置制御 機能モジュール表」の Position_Control（位置・速度制御モード）。
  * 対象までの前方距離 Y と追従距離（既定 100mm）の偏差から、前進の目標速度 v* を出す。
  *   e ＝ Y − 追従距離（遠いと正）
  *   |e| ≤ 不感帯（既定 5mm）なら v* ＝ 0 で、到達（arrived）を 1 にする
  *   それ以外は v* ＝ kp × e を、0〜min(vmax, 速度上限) で制限する（後退しないので、近すぎるときは 0）
  *   動作が許可されていない（enable＝0）、または位置を推定できない（estimated＝0）ときは v* ＝ 0
  *
  * 左右に分ける向き制御（heading_controller）と、左右それぞれの速度PIは、この外側で行う。
  * 内部の記憶（static）は持たない。
  ******************************************************************************
  */
#ifndef FOLLOW_CONTROLLER_H
#define FOLLOW_CONTROLLER_H

#include <stdint.h>
#include "target_estimator.h"

typedef struct
{
    float target_mm;     /* 追従距離 [mm] */
    float deadband_mm;   /* 不感帯 [mm]。|偏差| がこれ以下なら止まる */
    float kp;            /* 位置の比例ゲイン [mm/s / mm]（仮。実機で調整する） */
    float vmax;          /* 目標速度の上限 [mm/s] */
} FollowParam;

typedef struct
{
    float   v_ref;       /* 前進の目標速度 [mm/s]（0 以上） */
    uint8_t arrived;     /* 1: 追従距離に着いている（不感帯の中） */
} FollowOut;

/** 位置推定の結果 us と、動作の許可 enable、速度上限 speed_limit [mm/s]（障害物から）から、目標速度を求める。
 *  0:成功 / -1:引数がNULL / -2:現在距離なし（us->estimated＝0。出力はすべて 0） / -3:設定値が不正 */
int Follow_Control(const UsResult *us, uint8_t enable, float speed_limit, const FollowParam *param, FollowOut *out);

/** 障害物の速度上限 [mm/s]（SOFT-05）。内側センサ（1、2）の近い方を d として、CFG_OBSTACLE_SLOPE × (d − 停止距離)。
 *  停止距離以下で 0、最大 CFG_SPEED_MAX_MMPS。内側に有効なセンサがなければ CFG_SPEED_MAX_MMPS（状態管理の解除と同じ扱い）。 */
float Follow_SpeedLimit(const float dist_mm[US_SENSOR_NUM], const int no_resp[US_SENSOR_NUM]);

#endif /* FOLLOW_CONTROLLER_H */
