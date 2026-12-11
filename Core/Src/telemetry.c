/**
  ******************************************************************************
  * @file    telemetry.c
  * @brief   台車の状態の1行テキスト化と、受信した1行の解析（telemetry.h を参照）
  ******************************************************************************
  */
#include "telemetry.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *mode_name(DisplayMode m)
{
  switch (m) {
    case DISP_STOP:            return "STOP";
    case DISP_FOLLOW:          return "FOLLOW";
    case DISP_FOLLOW_OBSTACLE: return "OBST";
    case DISP_LOST:            return "LOST";
    case DISP_EMERGENCY:       return "EMERG";
    default:                   return "?";
  }
}

/* float を四捨五入して整数にする。NaN は 0、範囲外は lo/hi に丸める（int のオーバーフローを避ける）。 */
static int to_int(float v, float scale, int lo, int hi)
{
  float x = v * scale;
  if (x != x) return 0;                    /* NaN */
  if (x <= (float)lo) return lo;
  if (x >= (float)hi) return hi;
  return (int)lroundf(x);
}

static int hex_val(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void Telemetry_RxInit(TelRx *rx)
{
  rx->len = 0U;
  rx->overflow = 0U;
  rx->buf[0] = '\0';
}

const char *Telemetry_RxFeed(TelRx *rx, char c)
{
  if (c == '$') {                           /* 行の始まり。途中の内容は捨てて始め直す */
    rx->len = 1U;
    rx->overflow = 0U;
    rx->buf[0] = '$';
    return NULL;
  }
  if (rx->len == 0U) return NULL;           /* '$' を見る前の文字は捨てる */

  if (c == '\n') {
    const char *line = NULL;
    if (!rx->overflow) {
      rx->buf[rx->len] = '\0';
      line = rx->buf;
    }
    rx->len = 0U;                           /* 返した行は、次の Feed まで有効（buf は書き換えない） */
    rx->overflow = 0U;
    return line;
  }

  if (rx->overflow) return NULL;
  if (rx->len >= TEL_MAX_LINE + 1) {        /* '\r' の 1 文字ぶんの余裕を持たせて、それを超えたら捨てる */
    rx->overflow = 1U;
    return NULL;
  }
  rx->buf[rx->len++] = c;
  return NULL;
}

uint8_t Telemetry_Checksum(const char *body, size_t len)
{
  uint8_t x = 0;
  for (size_t i = 0; i < len; i++) x ^= (uint8_t)body[i];
  return x;
}

int Telemetry_Format(const FollowSnapshot *s, char *buf, size_t n)
{
  if (s == NULL || buf == NULL || n == 0) return -1;

  int d[4];
  for (int i = 0; i < 4; i++) {
    d[i] = (s->dist_mm[i] < 0.0f) ? -1 : to_int(s->dist_mm[i], 1.0f, 0, 99999);
  }

  /* 本体（'$' と '*' の間）を作ってから、チェックサムと改行をつける */
  char body[TEL_MAX_LINE + 16];
  int len = snprintf(body, sizeof(body), "ST,%s,%d,%d,%d,%d,%d,%d,%d,%d",
                     mode_name(s->mode), d[0], d[1], d[2], d[3],
                     s->estimated ? 1 : 0,
                     to_int(s->theta_rad, 1000.0f, -99999, 99999),
                     to_int(s->speed[0], 1.0f, -99999, 99999),
                     to_int(s->speed[1], 1.0f, -99999, 99999));
  if (len < 0 || (size_t)len >= sizeof(body)) return -1;

  /* "$" + body + "*XX\n" + NUL */
  size_t total = (size_t)len + 1 + 1 + 2 + 1;
  if (total + 1 > n) return -1;            /* 入りきらないときは何も書かない */

  int w = snprintf(buf, n, "$%s*%02X\n", body, (unsigned)Telemetry_Checksum(body, (size_t)len));
  if (w < 0 || (size_t)w >= n) { buf[0] = '\0'; return -1; }
  return w;
}

TelCmd Telemetry_ParseCommand(const char *line)
{
  if (line == NULL) return TEL_CMD_NONE;

  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) len--;   /* 末尾の改行を許容 */
  if (len == 0 || len > TEL_MAX_LINE) return TEL_CMD_NONE;
  if (line[0] != '$') return TEL_CMD_NONE;

  /* "$<body>*XX" : 末尾の 3 文字が "*XX" */
  if (len < 5 || line[len - 3] != '*') return TEL_CMD_NONE;
  int hi = hex_val(line[len - 2]);
  int lo = hex_val(line[len - 1]);
  if (hi < 0 || lo < 0) return TEL_CMD_NONE;

  const char *body = line + 1;
  size_t body_len = len - 4;               /* '$' と "*XX" を除く */
  if (Telemetry_Checksum(body, body_len) != (uint8_t)((hi << 4) | lo)) return TEL_CMD_NONE;

  static const char k_stop[] = "CMD,STOP";
  if (body_len == sizeof(k_stop) - 1 && memcmp(body, k_stop, body_len) == 0) return TEL_CMD_STOP;
  return TEL_CMD_NONE;
}
