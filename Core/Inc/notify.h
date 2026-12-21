/**
  ******************************************************************************
  * @file    notify.h
  * @brief   表示・報知（液晶とブザー）。表示モードを読んで連動する（Issue #37、R43、R44）
  *
  * 表示モード（DisplayMode）から、液晶の画面とブザーの鳴らし方を対応表（notify.c の s_table）で決める。
  * 表示モードを作るのは状態管理（state_manager.c）で、ここは読むだけ。
  *
  *   表示モード            液晶                         ブザー
  *   DISP_STOP             黄 + 四角 + STOP             1秒ON / 1秒OFF
  *   DISP_FOLLOW           緑 + 三角 + FOLLOW           OFF
  *   DISP_FOLLOW_OBSTACLE  緑 + 三角 + 壁 + OBSTACLE    2秒ON / 2秒OFF（停止中より遅い。D-05、BZ-04）
  *   DISP_LOST             黄 + 警告 + LOST             1秒ON / 1秒OFF
  *   DISP_EMERGENCY        黄 + 警告 + ESTOP            1秒ON / 1秒OFF
  *
  * 液晶の全画面の書き換えは約 0.12 秒かかるので、表示モードが変わったときだけ描く（LCD-06）。
  * ブザーは PB10（BUZZER_Pin）。HIGH で鳴る。
  ******************************************************************************
  */
#ifndef NOTIFY_H
#define NOTIFY_H

#include <stdint.h>
#include "common_types.h"

/** ブザーを止め、前回の表示を忘れる（次の Notify_Display で必ず描く）。液晶の初期化（Lcd_Init）は呼び出し側で行う。 */
void Notify_Init(void);

/** 表示モードが前回と違うときだけ、液晶を描き直す。描いたら 1、変わらなければ 0 を返す。
 *  SPI 送信に失敗したときも 0 を返し、描画済みとは覚えない（次に呼ばれたとき、同じモードでもやり直す）。 */
int Notify_Display(DisplayMode mode);

/** 表示モードに合わせてブザーを鳴らす／止める。10ms 程度の周期で呼ぶ。now_ms は HAL_GetTick() の値。 */
void Notify_Buzzer(DisplayMode mode, uint32_t now_ms);

/** ブザーを止める（テストの終了時など） */
void Notify_BuzzerOff(void);

#endif /* NOTIFY_H */
