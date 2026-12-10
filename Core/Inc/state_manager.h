/**
  ******************************************************************************
  * @file    state_manager.h
  * @brief   状態管理（追従中／停止中）と、見失い・障害物の判定（Issue #37、SOFT-02、SOFT-05、SOFT-06）
  *
  * 状態・判定層。ハードウェアには触らない（入力は引数で受け取り、結果は StateOut で返す）。
  * 10ms ごとに State_Update() を呼ぶ。
  *
  * 状態遷移（INP-01、Notion「状態管理」）:
  *   停止中 ＋ モータ電源が OFF→ON になった → 追従中
  *   追従中 ＋ モータ電源が OFF            → 停止中（要因：緊急停止）
  *   追従中 ＋ 見失い（4個とも検出なしが CFG_LOST_TIME_MS 続く）→ 停止中（要因：見失い）
  *   起動時にすでに電源が ON でも開始しない（OFF→ON の変化を待つ）。見失いの後の再開も OFF→ON。
  *
  * 障害物停止（D-05、D-15）: 内側センサ（1、2）の近い方が CFG_OBSTACLE_STOP_MM 以下になったら
  * obstacle_stop=1、CFG_OBSTACLE_RESUME_MM を超えたら 0。状態は追従中のまま。
  * 内側センサが2個とも無効（応答なし・範囲外）の間は、障害物停止を解除しない（遠ざかったと確認できるまで保つ）。
 * 追従の開始時にも障害物判定を行い、最初の出力から obstacle_stop を反映する。
 * 見失いと障害物の判定は追従中だけ行う（SOFT-11）。
  * 対象検出（StateOut.target_detected）と障害物の検出（StateOut.obstacle_detected。瞬時値）は、停止中も含めて
  * 毎周期更新する（開始前に認識できているかを見るため）。
  ******************************************************************************
  */
#ifndef STATE_MANAGER_H
#define STATE_MANAGER_H

#include <stdint.h>
#include "common_types.h"
#include "ultrasonic.h"

typedef struct {
  uint8_t  power_on;                   /* モータ電源（確定後）。1=ON。EmergencyStop_PowerOn() の値 */
  float    dist_mm[US_SENSOR_NUM];     /* 超音波の距離 [mm]（Ultrasonic_GetResult の値） */
  int      no_resp[US_SENSOR_NUM];     /* 1:応答なし */
  uint32_t now_ms;                     /* 現在時刻 [ms]（HAL_GetTick() の値。引数で受け取る） */
} StateIn;

/** 起動時に1回呼ぶ。起動直後は停止中。初期のモータ電源の状態を渡す（ONでも開始しない）。 */
void State_Init(uint8_t power_on, uint32_t now_ms);

/** 10ms ごとに呼ぶ。状態を更新して out に書く。 */
void State_Update(const StateIn *in, StateOut *out);

/** 表示モードの名前（シリアル出力用）。範囲外なら "?"。 */
const char *State_DisplayModeName(DisplayMode m);

#endif /* STATE_MANAGER_H */
