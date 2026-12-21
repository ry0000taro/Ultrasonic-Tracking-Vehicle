/**
  ******************************************************************************
  * @file    common_types.h
  * @brief   層をまたいで使う共通の型（Issue #43、#37）
  *
  * 4層構成（SOFT-01：表示・操作 → 状態・判定 → 制御 → ドライバ）で、状態・判定層が決めた結果を
  * 表示・報知（液晶・ブザー）と制御層へ渡すための型。番号は Notion「関数一覧」8章に合わせる。
  *
  * 状態は「追従中」「停止中」の2つだけ（SOFT-02、D-04）。「異常」状態は追加しない。
  * 障害物停止は状態を変えず、StateOut.obstacle_stop で表す（D-05）。
  * 液晶とブザーは、状態管理が導く DisplayMode（表示モード）だけを読んで動く（判断を1か所に集める）。
  ******************************************************************************
  */
#ifndef COMMON_TYPES_H
#define COMMON_TYPES_H

#include <stdint.h>

/* 状態（SOFT-02） */
typedef enum {
  STATE_FOLLOW = 0,     /* 追従中 */
  STATE_STOP   = 1      /* 停止中（起動直後も停止中） */
} State;

/* 停止中の要因（SOFT-02）。追従中は CAUSE_NONE */
typedef enum {
  CAUSE_NONE = 0,       /* 要因なし（追従中、または起動直後でまだ開始していない） */
  CAUSE_EMERGENCY,      /* 緊急停止（モータ電源 OFF。INP-01、emergency_stop.h） */
  CAUSE_LOST,           /* 見失い（R42）。再開はモータ電源の OFF→ON */
  CAUSE_STALL           /* 拘束（SOFT-08、D-11）。型だけ用意。実装は ENC-02 が決まってから */
} StopCause;

/* 走行モード（D-07：切り替え方法は保留。当面は追従だけ） */
typedef enum {
  CTRL_MODE_FOLLOW = 0
} CtrlMode;

/* 表示モード。液晶とブザーはこの値だけを読む（Issue #37 案B） */
typedef enum {
  DISP_STOP = 0,        /* 停止中（起動直後など、要因なし） */
  DISP_FOLLOW,          /* 追従中 */
  DISP_FOLLOW_OBSTACLE, /* 追従中の障害物停止（状態は追従中のまま） */
  DISP_LOST,            /* 停止中：見失い */
  DISP_EMERGENCY,       /* 停止中：緊急停止 */
  DISP_MODE_NUM
} DisplayMode;

/* 状態・判定層の出力。表示・報知と制御層が読む（読むだけで、書き換えない） */
typedef struct {
  State       state;          /* 追従中 / 停止中 */
  StopCause   stop_cause;     /* 停止中の要因。追従中は CAUSE_NONE */
  CtrlMode    ctrl_mode;      /* 走行モード */
  uint8_t     enable;         /* 1: 制御層がモータを動かしてよい（追従中で、障害物停止でないとき） */
  uint8_t     obstacle_stop;  /* 1: 障害物で止まっている（状態は追従中のまま。D-05、BZ-04） */
  DisplayMode display_mode;   /* 上の値から導いた表示モード */
  uint8_t     target_detected;    /* 1: 今、追従対象を検出している（4個のどれかが CFG_DETECT_MAX_MM 以内。
                                     停止中も毎周期更新する） */
  uint8_t     position_jump;      /* 1: 位置（X, Y）の急変を検出して CFG_LOST_JUMP_HOLD_MS 以内（確認用。停止中も更新。
                                     CFG_LOST_JUMP_ENABLE=0 でも出す） */
  uint8_t     obstacle_detected;  /* 1: 今、内側センサが CFG_OBSTACLE_STOP_MM 以下（確認用。停止中も毎周期更新する。
                                     ヒステリシスなしの瞬時値で、停止の判断には obstacle_stop を使う） */
} StateOut;

/* 制御層への指令。左右の目標速度 [mm/s]（後退禁止のため 0 以上。D-02、SOFT-04）。
 * 左 = Motor1 + Encoder1、右 = Motor2 + Encoder2（ENC-08） */
typedef struct {
  float left_mmps;
  float right_mmps;
} ControlCmd;

#endif /* COMMON_TYPES_H */
