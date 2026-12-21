/**
  ******************************************************************************
  * @file    position_controller.h
  * @brief   位置制御器（Issue #31 / 親 #3）
  *
  * 入力を「偏差」、出力を「ゲイン後の操作量」とする。
  * 今は P 制御だけだが、後で PI / PID に変える可能性があるため、制御の中身をこのファイルに閉じ込める。
  * 呼び出し側（テストなど）は PosCtrl_Update() に偏差を渡して戻り値を使うだけなので、
  * 中身を差し替えても呼び出し側は変えなくてよい。
  *
  * 単位は呼び出し側が決める（例：偏差 [mm] → 出力 duty [%]。このときゲインは [%/mm]）。
  * 出力の上下限・最小値・不感帯・後退の禁止は、ここでは扱わず、呼び出し側が行う。
  ******************************************************************************
  */
#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

typedef struct
{
    float kp;       /* 比例ゲイン */
    float ki;       /* 積分ゲイン（0 なら P 制御）。単位は kp x [1/s] */
    float dt_s;     /* 制御周期 [s]（積分に使う） */
    float i_max;    /* 積分項の上限（出力と同じ単位。アンチワインドアップ） */
    float i_term;   /* 積分項（ki x 偏差の積分。出力と同じ単位） */
    float kd;       /* 微分ゲイン（0 なら微分なし）。単位は kp x [s] */
    float e_prev;   /* 前回の偏差 */
    int   e_valid;  /* 1: e_prev が有効（Reset 直後の最初の 1 回は微分しない） */
} PosCtrl;

/* 制御器を初期化する（内部状態があればここで 0 にする） */
void PosCtrl_Init(PosCtrl *c, float kp);

/* 積分を有効にして PI 制御にする。Init の後に呼ぶ。ki = 0 なら P 制御のまま */
void PosCtrl_SetI(PosCtrl *c, float ki, float dt_s, float i_max);

/* 微分を有効にして PID 制御にする。SetI の後に呼ぶ（dt_s は SetI と同じ値）。kd = 0 なら微分なし */
void PosCtrl_SetD(PosCtrl *c, float kd, float dt_s);

/* 制御開始時などに内部状態を捨てる（積分項を 0 に、前回の偏差を無効にする） */
void PosCtrl_Reset(PosCtrl *c);

/* 偏差を受け取り、操作量 = kp x 偏差 + 積分項 + kd x 偏差の変化率 を返す（積分項は 0〜i_max に制限。後退しないので負にはしない） */
float PosCtrl_Update(PosCtrl *c, float error);

#endif /* POSITION_CONTROLLER_H */
