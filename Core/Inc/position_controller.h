/**
  ******************************************************************************
  * @file    position_controller.h
  * @brief   位置制御器（Issue #31 / 親 #3）。P 制御と PID 制御
  *
  * 入力を「偏差」、出力を「ゲイン後の操作量」とする。
  * 制御の中身をこのファイルに閉じ込め、呼び出し側は偏差を渡して戻り値を使うだけにする。
  *
  * - P 制御（PosCtrl_Init / PosCtrl_Update）: 内部状態を持たない。追従制御（follow_controller.c）が使う
  * - PID 制御（PosCtrl_InitPID / PosCtrl_UpdatePID）: 積分値と前回偏差を持つ。位置制御テスト（Test 5）が使う
  *
  * 単位は呼び出し側が決める（例：偏差 [mm] → 出力 duty [%]。このとき kp は [%/mm]、ki は [%/(mm·s)]、
  * kd は [%/(mm/s)]）。
  * 出力の上下限・最小値・不感帯・後退の禁止は、ここでは扱わず、呼び出し側が行う。
  ******************************************************************************
  */
#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

typedef struct
{
    float kp;           /* 比例ゲイン */
    float ki;           /* 積分ゲイン（0 なら積分しない） */
    float kd;           /* 微分ゲイン（0 なら微分しない） */
    float integ_max;    /* 積分項（ki × integ）の上限。±この値で止める（出力と同じ単位） */
    float integ_zone;   /* 偏差の絶対値がこれ以下のときだけ積分する（0 以下なら常に積分）。遠いうちに積分がたまるのを防ぐ */
    float d_tau;        /* 微分のローパスの時定数 [s] */
    float integ;        /* 積分値（偏差 × 時間の累計） */
    float prev_error;   /* 前回の偏差 */
    float d_filt;       /* ローパス後の偏差の変化率 */
    unsigned char has_prev;  /* 1: prev_error が有効（Reset 直後の 1 回目は 0） */
} PosCtrl;

/* P 制御として初期化する（ki = kd = 0） */
void PosCtrl_Init(PosCtrl *c, float kp);

/* PID 制御として初期化する */
void PosCtrl_InitPID(PosCtrl *c, float kp, float ki, float kd,
                     float integ_max, float integ_zone, float d_tau);

/* 制御開始時などに内部状態（積分値・前回偏差）を捨てる */
void PosCtrl_Reset(PosCtrl *c);

/* 偏差を受け取り、P 制御の操作量（kp × 偏差）を返す。内部状態は使わない・変えない */
float PosCtrl_Update(PosCtrl *c, float error);

/* 偏差と周期 dt [s] を受け取り、PID 制御の操作量を返す */
float PosCtrl_UpdatePID(PosCtrl *c, float error, float dt);

#endif /* POSITION_CONTROLLER_H */
