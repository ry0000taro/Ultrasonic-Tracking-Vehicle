/**
  ******************************************************************************
  * @file    follow_service.h
  * @brief   追従サービス：追従の 1 周期分の処理をまとめたもの（Issue #48）
  *
  * 超音波 4 個 → 位置推定 → 状態管理 → 位置P → 向き制御 → 加速制限 → 左右の速度PI → モータ、
  * とブザー・液晶の連動を、1 周期（CFG_STATE_LOOP_MS = 10ms）ごとに FollowService_Step() で進める。
  * シリアルや時刻待ちは持たない。周期を守って呼ぶのは呼び出し側（メニュー c、本番実行 d）。
  *
  * 液晶（lcd=1）: 描画に約 0.12 秒かかり、その間は制御が止まる。そこで表示モードが変わった周期だけ、
  * モータの出力を 0 にして、速度PI・加速制限・速度の履歴を初期化してから描く。描いた周期は
  * Step が 1 を返す。呼び出し側は、now（ログの時刻）と次の周期の基準時刻を HAL_GetTick() で取り直すこと
  * （遅れを取り戻して連続で回さない）。
  *
  * 注意:
  *   - FollowService_Init() を呼ぶ前に、Step / Stop を呼ばないこと（パラメータや状態が未初期化のまま走る）。
  *   - Init は、モータ電源 OFF での出力 0 ラッチ（緊急停止の監視）を有効にする。Init を呼んだら、
  *     中止するときも、終わるときも、必ず FollowService_Stop() を呼んで、監視を無効に戻すこと。
  *
  * 使い方:
  *   if (FollowService_Init(drive, lcd, &ok_mask) != 0 && drive) { FollowService_Stop(); 中止 }
  *   loop {
  *     10ms ごとに  now = HAL_GetTick();
  *                  if (FollowService_Step(now)) { now = HAL_GetTick(); t_next = now; }
  *   }
  *   FollowService_Stop();
  ******************************************************************************
  */
#ifndef FOLLOW_SERVICE_H
#define FOLLOW_SERVICE_H

#include <stdint.h>
#include "common_types.h"

/** 直近の周期の値（CSV やログ用）。読むだけ。 */
typedef struct {
  DisplayMode mode;          /* 表示モード */
  float       dist_mm[4];    /* 超音波の距離（無効は負） */
  int         estimated;     /* 1: 位置を推定できた */
  float       y_mm;          /* 前方距離 Y */
  float       theta_rad;     /* 向き θ */
  float       v_lim;         /* 障害物の速度上限 [mm/s] */
  float       v_ref;         /* 位置Pの目標速度 [mm/s] */
  float       ref[2];        /* 加速制限後の目標速度（左, 右）[mm/s] */
  float       speed[2];      /* 現在速度（左, 右）[mm/s] */
  float       duty[2];       /* モータへ出した duty（左, 右）[%] */
  uint32_t    lcd_fail;      /* 液晶の描画（SPI 送信）に失敗した回数。増え続けるなら描けていない */
} FollowSnapshot;

/** 開始前の準備。モータを 0 にし、超音波・状態管理・報知を初期化する。lcd=1 なら液晶も初期化して STOP を描く。
 *  超音波の接続確認の結果を返す（0:全部応答 / 0 以外:応答しないセンサあり。ok_mask は応答したセンサのビット）。
 *  drive=0 なら、モータは回さない（モニタだけ）。応答しないセンサがあっても、中止するかどうかは呼び出し側が決める。 */
int FollowService_Init(uint8_t drive, uint8_t lcd, uint8_t *ok_mask);

/** 1 周期進める。now は HAL_GetTick() の値。液晶を描いて制御が止まったら 1、そうでなければ 0 を返す。 */
uint8_t FollowService_Step(uint32_t now);

/** 止める。モータ 0、ブザー OFF、緊急停止の監視を無効に戻してラッチを解除する。 */
void FollowService_Stop(void);

/** 直近の周期の値 */
const FollowSnapshot *FollowService_Snapshot(void);

#endif /* FOLLOW_SERVICE_H */
