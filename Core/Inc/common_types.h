/**
  ******************************************************************************
  * @file    common_types.h
  * @brief   層をまたいで使う共通の型（Issue #43）
  *
  * 4層構成（SOFT-01：表示・操作 → 状態・判定 → 制御 → ドライバ）で、状態・判定層が決めた結果を
  * 表示・報知（液晶・ブザー）と制御層へ渡すための型。まだ使う処理は実装されていない（#37 などで使う）。
  *
  * 状態は「追従中」「停止中」の2つだけ（SOFT-02、D-04）。「異常」状態は追加しない。
  * lcd.h の LcdState（STOP / FOLLOW / ERROR / FOLLOW_OBSTACLE）は液晶の画面の種類で、この型とは別。
  * StateOut から LcdState への変換は表示・報知の側で行う（追従中＋障害物停止 → LCD_STATE_FOLLOW_OBSTACLE、
  * 停止中 → LCD_STATE_STOP）。LCD_STATE_ERROR は D-04 により本番では使わない。
  ******************************************************************************
  */
#ifndef COMMON_TYPES_H
#define COMMON_TYPES_H

#include <stdint.h>

/* 状態（SOFT-02） */
typedef enum {
  STATE_STOPPED = 0,    /* 停止中（起動直後も停止中） */
  STATE_FOLLOWING       /* 追従中 */
} VehicleState;

/* 停止中の要因（SOFT-02）。状態が追従中のときは CAUSE_NONE */
typedef enum {
  CAUSE_NONE = 0,       /* 要因なし（追従中、または起動直後でまだ開始していない） */
  CAUSE_ESTOP,          /* 緊急停止（モータ電源 OFF。INP-01、emergency_stop.h） */
  CAUSE_LOST,           /* 見失い（R42）。再開はモータ電源の OFF→ON */
  CAUSE_STALL           /* 拘束（SOFT-08、D-11）。型だけ用意。実装は ENC-02 が決まってから */
} StopCause;

/* 状態・判定層の出力。表示・報知が読む */
typedef struct {
  VehicleState state;           /* 追従中 / 停止中 */
  StopCause    cause;           /* 停止中の要因。追従中は CAUSE_NONE */
  uint8_t      obstacle_stop;   /* 1: 障害物で止まっている（状態は追従中のまま。D-05、BZ-04、#37 案B） */
} StateOut;

/* 制御層への指令。左右の目標速度 [mm/s]（後退禁止のため 0 以上。D-02、SOFT-04）。
 * 左 = Motor1 + Encoder1、右 = Motor2 + Encoder2（ENC-08） */
typedef struct {
  float left_mmps;
  float right_mmps;
} ControlCmd;

#endif /* COMMON_TYPES_H */
