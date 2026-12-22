/**
  ******************************************************************************
  * @file    notify.c
  * @brief   表示・報知（液晶とブザー）。表示モード → 画面・ブザーの対応表（Issue #37）
  ******************************************************************************
  */
#include "notify.h"
#include "lcd.h"
#include "config.h"
#include "main.h"

/* 表示モード → 画面、ブザーのパターン（ON/OFF の時間 [ms]。on_ms=0 は鳴らさない） */
typedef struct {
  LcdState lcd;
  uint32_t on_ms;
  uint32_t off_ms;
} NotifyEntry;

static const NotifyEntry s_table[DISP_MODE_NUM] = {
  /* DISP_STOP             */ { LCD_STATE_STOP,            CFG_BUZZER_STOP_ON_MS,     CFG_BUZZER_STOP_OFF_MS     },
  /* DISP_FOLLOW           */ { LCD_STATE_FOLLOW,          0U,                        0U                         },
  /* DISP_FOLLOW_OBSTACLE  */ { LCD_STATE_FOLLOW_OBSTACLE, CFG_BUZZER_OBSTACLE_ON_MS, CFG_BUZZER_OBSTACLE_OFF_MS },
  /* DISP_LOST             */ { LCD_STATE_LOST,            CFG_BUZZER_STOP_ON_MS,     CFG_BUZZER_STOP_OFF_MS     },
  /* DISP_EMERGENCY        */ { LCD_STATE_ESTOP,           CFG_BUZZER_STOP_ON_MS,     CFG_BUZZER_STOP_OFF_MS     },
};

static int          s_drawn_valid;       /* 1: s_drawn_mode は描画済み */
static DisplayMode  s_drawn_mode;
static int          s_buzzer_valid;      /* 1: s_buzzer_mode / s_buzzer_t0 は有効 */
static DisplayMode  s_buzzer_mode;
static uint32_t     s_buzzer_t0;         /* このパターンを始めた時刻（表示モードが変わったとき更新） */

static void buzzer_write(int on)
{
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Notify_Init(void)
{
  buzzer_write(0);
  s_drawn_valid  = 0;
  s_buzzer_valid = 0;
}

int Notify_Display(DisplayMode mode)
{
  if (mode >= DISP_MODE_NUM) return 0;
  if (s_drawn_valid && s_drawn_mode == mode) return 0;

#if CFG_LCD_REINIT_BEFORE_DRAW
  if (s_drawn_valid) (void)Lcd_Init();            /* 切り分け用: 2 枚目以降は、毎回初期化し直してから描く */
#endif
  if (!Lcd_DrawState(s_table[mode].lcd)) {        /* SPI が失敗したら描画済みにせず、次の周期でやり直す */
    s_drawn_valid = 0;
    return 0;
  }
  s_drawn_mode  = mode;
  s_drawn_valid = 1;
  return 1;
}

void Notify_Buzzer(DisplayMode mode, uint32_t now_ms)
{
  if (mode >= DISP_MODE_NUM) { buzzer_write(0); return; }

  const NotifyEntry *e = &s_table[mode];
  if (e->on_ms == 0U) {                           /* 鳴らさないモード */
    buzzer_write(0);
    s_buzzer_valid = 0;
    return;
  }

  if (!s_buzzer_valid || s_buzzer_mode != mode) { /* 鳴らすモードに入った（またはモードが変わった）→ ON から始める */
    s_buzzer_mode  = mode;
    s_buzzer_t0    = now_ms;
    s_buzzer_valid = 1;
  }

  uint32_t phase = (now_ms - s_buzzer_t0) % (e->on_ms + e->off_ms);
  buzzer_write(phase < e->on_ms);
}

void Notify_BuzzerOff(void)
{
  buzzer_write(0);
  s_buzzer_valid = 0;
}
