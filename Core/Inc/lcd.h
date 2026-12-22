/**
  ******************************************************************************
  * @file    lcd.h
  * @brief   液晶 MSP2807（2.8インチ 240x320 SPI）の簡易ドライバ（Issue #18）
  *
  * 配線（ピン確定 2026-11-20。docs/pin_assignment.md v0.4）:
  *   CS=PB12(GPIO)  RESET=PA10(GPIO)  DC/RS=PB14(GPIO)
  *   SCK=PB13(SPI2_SCK)  SDI=PB15(SPI2_MOSI)  ※液晶は受信のみ（MISO 不要）
  *
  * 駆動ICは ILI9341 を仮定している（MSP2807 は一般に ILI9341。ドキュメント上は未確認）。
  * SPI2 は CubeMX 生成の hspi2（Mode0、8bit、MSB first、約5.25MHz）を使う。
  ******************************************************************************
  */
#ifndef LCD_H
#define LCD_H

#include "main.h"

/* 横向き（MADCTL=0x28）: 幅 320 x 高さ 240。縦向きに戻すなら 240 x 320 にして MADCTL を 0x48 にする */
#define LCD_WIDTH   320U
#define LCD_HEIGHT  240U

/* RGB565 の色（R5 G6 B5） */
#define LCD_RGB(r, g, b)  ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
#define LCD_BLACK   0x0000U
#define LCD_WHITE   0xFFFFU

/* 液晶をハードウェアリセットして初期化する。CS/RESET/DC の GPIO 出力は CubeMX が設定済み。 */
/* SPI 送信がすべて成功したら 1、1回でも失敗したら 0 を返す（液晶が実際に受け取ったかまでは分からない）。 */
int Lcd_Init(void);

/* 画面全体を1色で塗りつぶす。戻り値は Lcd_Init と同じ */
int Lcd_FillScreen(uint16_t color);

/* 状態表示（停止中 / 追従中 / 追従中の障害物停止 / 見失い / 緊急停止）。「エラー」状態はない（D-04） */
typedef enum {
  LCD_STATE_STOP = 0,    /* 停止中: 黄の背景 + 黒い四角 + "STOP" */
  LCD_STATE_FOLLOW,      /* 追従中: 緑の背景 + 白い右向き三角 + "FOLLOW" */
  LCD_STATE_FOLLOW_OBSTACLE, /* 追従中の障害物停止: 追従中と同じ緑の背景・三角・"FOLLOW" に、前方の壁と "OBSTACLE" を足す
                                (状態は追従中のまま。#37 案B) */
  LCD_STATE_LOST,        /* 停止中（見失い）: 黄の背景 + 黒い警告三角 + "LOST" */
  LCD_STATE_ESTOP        /* 停止中（緊急停止）: 黄の背景 + 黒い警告三角 + "ESTOP" */
} LcdState;

/* 状態を画面全体に表示する。日本語フォントがないため、文字は英字（STOP / FOLLOW / OBSTACLE / LOST / ESTOP）。 */
/** 状態画面を全画面に描く。SPI 送信がすべて成功したら 1、1回でも失敗したら 0 を返す。 */
int Lcd_DrawState(LcdState s);

#endif /* LCD_H */
