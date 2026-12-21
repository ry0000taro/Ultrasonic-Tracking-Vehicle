/**
  ******************************************************************************
  * @file    drive.h
  * @brief   モータ駆動とエンコーダ読み取り（ドライバ層）。motor_encoder_test.c から切り出した（Issue #48）
  *
  * エンコーダのプルアップ設定（GPIO）は、呼び出し側（MotorEncoderTest_Init）が Drive_Init の前に済ませる。
  * Motor*_Set は緊急停止を見ない。止めるときは 0 を出すこと。
  ******************************************************************************
  */
#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>

#define PWM_PERIOD      55999UL     /* CubeMX の TIM2/TIM13/TIM14 の Period と同値 */
#define PWM_DUTY_MAX      100       /* Motor_Set が出せる duty の上限 [%]（ハード上の上限） */

/** エンコーダ（TIM1, TIM4）と PWM（TIM2, TIM13, TIM14）のタイマを開始し、モータを停止（duty 0）にする。起動時に 1 回呼ぶ。 */
void Drive_Init(void);

/** Motor1（論理）= 左: IN1=PA1 (TIM2_CH2), IN2=PA0 (TIM2_CH1)。正で正転、負で逆転、0 で空転（TB67H450）。 */
void Motor1_Set(int16_t duty_percent);

/** Motor2（論理）= 右: IN1=PA6 (TIM13_CH1), IN2=PA7 (TIM14_CH1) */
void Motor2_Set(int16_t duty_percent);

/** エンコーダの累積カウント（x4 逓倍、16bit の一周を吸収した 32bit）。読むたびに差分を足すので、周期的に呼ぶこと。 */
int32_t Encoder1_Get(void);
int32_t Encoder2_Get(void);
void    Encoder1_Reset(void);
void    Encoder2_Reset(void);

#endif /* DRIVE_H */
