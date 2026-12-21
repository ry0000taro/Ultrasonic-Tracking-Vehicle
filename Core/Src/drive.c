/**
  ******************************************************************************
  * @file    drive.c
  * @brief   モータ駆動（TB67H450）とエンコーダ読み取り。motor_encoder_test.c から移した（Issue #48）
  ******************************************************************************
  */
#include "drive.h"
#include "main.h"
#include <stdlib.h>

extern TIM_HandleTypeDef htim1;     /* Encoder1（CubeMX 生成） */
extern TIM_HandleTypeDef htim2;     /* Motor1（左）PWM */
extern TIM_HandleTypeDef htim4;     /* Encoder2 */
extern TIM_HandleTypeDef htim13;    /* Motor2（右）IN1 (PA6) */
extern TIM_HandleTypeDef htim14;    /* Motor2（右）IN2 (PA7) */

void Drive_Init(void)
{
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    HAL_TIM_PWM_Start(&htim2,  TIM_CHANNEL_2);     /* Motor1（左）IN1 (PA1) */
    HAL_TIM_PWM_Start(&htim2,  TIM_CHANNEL_1);     /* Motor1（左）IN2 (PA0) */
    HAL_TIM_PWM_Start(&htim13, TIM_CHANNEL_1);     /* Motor2（右）IN1 (PA6) */
    HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);     /* Motor2（右）IN2 (PA7) */

    Motor1_Set(0);
    Motor2_Set(0);
}

/* ============================================================
   Motor Control（TB67H450）
   positive -> forward (IN1=PWM, IN2=0) / negative -> reverse (IN1=0, IN2=PWM) / zero -> coast
   ============================================================ */

/* duty をクランプし、正転側 CCR / 逆転側 CCR に振り分ける共通処理 */
static void Motor_Set(TIM_HandleTypeDef *h_in1, uint32_t ch_in1,
                      TIM_HandleTypeDef *h_in2, uint32_t ch_in2, int16_t duty_percent)
{
    if (duty_percent >  PWM_DUTY_MAX) duty_percent =  PWM_DUTY_MAX;
    if (duty_percent < -PWM_DUTY_MAX) duty_percent = -PWM_DUTY_MAX;

    uint32_t cmp = (uint32_t)((PWM_PERIOD + 1U) * (uint32_t)abs(duty_percent) / 100U);

    __HAL_TIM_SET_COMPARE(h_in1, ch_in1, (duty_percent > 0) ? cmp : 0U);
    __HAL_TIM_SET_COMPARE(h_in2, ch_in2, (duty_percent < 0) ? cmp : 0U);
}

/* 実機で確認（2026-12-18）：基板の配線上、Encoder1 の車輪（左）を回すのは PA1/PA0 側のモータ、
 * Encoder2 の車輪（右）を回すのは PA6/PA7 側のモータだった。位置制御・速度制御・向き制御は
 * 「Motor1 = Encoder1 の車輪（左）、Motor2 = Encoder2 の車輪（右）」の前提で書かれているので、
 * 出力先をここで入れ替えて合わせる。 */

/* Motor1（論理）= 左：IN1=PA1 (TIM2_CH2), IN2=PA0 (TIM2_CH1) */
void Motor1_Set(int16_t duty_percent)
{
    Motor_Set(&htim2, TIM_CHANNEL_2, &htim2, TIM_CHANNEL_1, duty_percent);
}

/* Motor2（論理）= 右：IN1=PA6 (TIM13_CH1), IN2=PA7 (TIM14_CH1) */
void Motor2_Set(int16_t duty_percent)
{
    Motor_Set(&htim13, TIM_CHANNEL_1, &htim14, TIM_CHANNEL_1, duty_percent);
}

/* ============================================================
   Encoder Functions（x4 resolution）
   ============================================================ */

/* 16bit タイマのカウンタは 65535 の次に 0 へ戻る（一周する）。
 * そのまま使うと、境界をまたいだ瞬間に値と差分が大きく飛ぶ。
 * そこで「前回の読み値との差」を一周を考慮して求め、32bit の累積カウントに足していく。
 * 前提: 読み出しの間隔で進むカウントが 32768 未満であること。 */
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint16_t last;      /* 前回読んだカウンタ値 */
    int32_t  total;     /* 累積カウント */
} EncoderCount;

static EncoderCount s_enc1 = { &htim1, 0U, 0 };
static EncoderCount s_enc2 = { &htim4, 0U, 0 };

static int32_t Encoder_Get(EncoderCount *e)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(e->htim);
    e->total += (int16_t)(uint16_t)(now - e->last);     /* 16bit の引き算で一周を吸収し、符号付きにする */
    e->last   = now;
    return e->total;
}

static void Encoder_Reset(EncoderCount *e)
{
    __HAL_TIM_SET_COUNTER(e->htim, 0);
    e->last  = 0U;
    e->total = 0;
}

int32_t Encoder1_Get(void)   { return Encoder_Get(&s_enc1); }
void    Encoder1_Reset(void) { Encoder_Reset(&s_enc1); }
int32_t Encoder2_Get(void)   { return Encoder_Get(&s_enc2); }
void    Encoder2_Reset(void) { Encoder_Reset(&s_enc2); }
