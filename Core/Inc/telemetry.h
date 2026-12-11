/**
  ******************************************************************************
  * @file    telemetry.h
  * @brief   台車の状態を1行のテキストにする／受信した1行をコマンドにする（Android 表示用の通信。範囲外の追加機能）
  *
  * ハードウェア（UART）には触らない純粋ロジック。送受信は呼び出し側が行う。
  *
  * 台車 → 画面（Telemetry_Format）:
  *   $ST,<状態>,<距離0>,<距離1>,<距離2>,<距離3>,<推定OK>,<θ[mrad]>,<速度左[mm/s]>,<速度右[mm/s]>*XX\n
  *   例: $ST,FOLLOW,412,380,395,430,1,-120,150,148*XX\n
  *   - 状態: STOP / FOLLOW / OBST / LOST / EMERG（DisplayMode と 1 対 1。範囲外は ?）
  *   - 距離: mm の整数。検出なし（負の値）は -1。
  *   - θ: rad × 1000 の整数（printf の %f を使わないため）。速度: mm/s の整数。
  *   - XX: '$' と '*' の間の文字の XOR（16 進 2 桁、大文字）。
  *
  * 画面 → 台車（Telemetry_ParseCommand）:
  *   $CMD,STOP*XX\n    停止（末尾の \r\n も可）。開始コマンドは作らない（開始は電源スイッチ）。
  ******************************************************************************
  */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stddef.h>
#include <stdint.h>
#include "follow_service.h"

typedef enum {
  TEL_CMD_NONE = 0,   /* コマンドではない／壊れている */
  TEL_CMD_STOP        /* 停止 */
} TelCmd;

#define TEL_MAX_LINE 64   /* 受け付ける 1 行の最大長（\r\n を除く） */

/** 受信した文字を 1 行にまとめるための作業領域。Telemetry_RxInit で初期化して使う。 */
typedef struct {
  char    buf[TEL_MAX_LINE + 3];
  uint8_t len;        /* 溜まっている文字数。0 は「'$' をまだ見ていない」 */
  uint8_t overflow;   /* 1: 長すぎる行。次の '\n' まで捨てる */
} TelRx;

void Telemetry_RxInit(TelRx *rx);

/** 受信した 1 文字を渡す。'\n' で行がそろったら、その行（NUL 終端。'$' から。末尾に '\r' が付くことがある）の先頭を返す。
 *  まだそろわないときは NULL。返した行は、次に Telemetry_RxFeed を呼ぶまで有効。
 *  - '$' が来たら、途中の内容を捨てて、そこから始め直す（ゴミ文字のあとでも復帰できる）。
 *  - '$' を見る前の文字（途中から受け始めた場合や、単独の改行）は捨てる。
 *  - TEL_MAX_LINE を超える行は、次の '\n' まで捨てる。 */
const char *Telemetry_RxFeed(TelRx *rx, char c);

/** body（'$' と '*' の間の文字）の XOR。 */
uint8_t Telemetry_Checksum(const char *body, size_t len);

/** s を 1 行にして buf に書く（NUL 終端つき）。書いた文字数（NUL を除く）を返す。
 *  buf に入りきらないとき、s か buf が NULL のときは、何も書かずに -1 を返す。 */
int Telemetry_Format(const FollowSnapshot *s, char *buf, size_t n);

/** 受信した 1 行（NUL 終端）をコマンドにする。形式・チェックサムが正しいものだけ受け付け、他は TEL_CMD_NONE。 */
TelCmd Telemetry_ParseCommand(const char *line);

#endif /* TELEMETRY_H */
