/* Android 表示用の通信（telemetry.c）の単体テスト。整形・チェックサム・コマンド解析。 */
#include "minitest.h"
#include "telemetry.h"
#include <string.h>

static FollowSnapshot make_snap(void)
{
  FollowSnapshot s;
  memset(&s, 0, sizeof(s));
  s.mode = DISP_FOLLOW;
  s.dist_mm[0] = 412.0f; s.dist_mm[1] = 380.0f; s.dist_mm[2] = 395.0f; s.dist_mm[3] = 430.0f;
  s.estimated = 1;
  s.theta_rad = -0.12f;
  s.speed[0] = 150.0f; s.speed[1] = 148.0f;
  return s;
}

static void test_checksum_known_values(void)
{
  CHECK(Telemetry_Checksum("A", 1) == 0x41);
  CHECK(Telemetry_Checksum("CMD,STOP", 8) == 0x7E);
  CHECK(Telemetry_Checksum("", 0) == 0x00);
  CHECK(Telemetry_Checksum("AA", 2) == 0x00);                 /* 同じ文字 2 つは打ち消し合う */
}

static void test_format_normal(void)
{
  FollowSnapshot s = make_snap();
  char buf[96];
  int n = Telemetry_Format(&s, buf, sizeof(buf));
  CHECK(n > 0);
  CHECK(strcmp(buf, "$ST,FOLLOW,412,380,395,430,1,-120,150,148*18\n") == 0);
  CHECK((size_t)n == strlen(buf));
}

static void test_format_invalid_distance_is_minus_one(void)
{
  FollowSnapshot s = make_snap();
  s.dist_mm[1] = -1.0f;
  s.dist_mm[3] = -250.0f;
  s.estimated = 0;
  char buf[96];
  CHECK(Telemetry_Format(&s, buf, sizeof(buf)) > 0);
  CHECK(strstr(buf, ",412,-1,395,-1,0,") != NULL);
}

static void test_format_rounding_and_theta_mrad(void)
{
  FollowSnapshot s = make_snap();
  s.dist_mm[0] = 412.6f;                                      /* 四捨五入 → 413 */
  s.theta_rad = 0.0f;
  s.speed[0] = -150.4f;                                       /* → -150 */
  s.speed[1] = -0.2f;                                         /* → 0（"-0" にならない） */
  char buf[96];
  CHECK(Telemetry_Format(&s, buf, sizeof(buf)) > 0);
  CHECK(strncmp(buf, "$ST,FOLLOW,413,", 15) == 0);
  CHECK(strstr(buf, ",1,0,-150,0*") != NULL);

  s.theta_rad = 1.5708f;                                      /* π/2 → 1571 mrad */
  CHECK(Telemetry_Format(&s, buf, sizeof(buf)) > 0);
  CHECK(strstr(buf, ",1,1571,") != NULL);
}

static void test_format_out_of_range_values_are_clamped(void)
{
  FollowSnapshot s = make_snap();
  s.dist_mm[0] = 1e30f;
  s.theta_rad = NAN;
  s.speed[0] = -1e30f;
  s.speed[1] = INFINITY;
  char buf[96];
  CHECK(Telemetry_Format(&s, buf, sizeof(buf)) > 0);          /* 落ちない・UB にならない */
  CHECK(strstr(buf, "$ST,FOLLOW,99999,") == buf);
  CHECK(strstr(buf, ",1,0,-99999,99999*") != NULL);           /* NaN は 0 */
}

static void test_format_all_display_modes(void)
{
  static const char *const k_name[DISP_MODE_NUM] = { "STOP", "FOLLOW", "OBST", "LOST", "EMERG" };
  FollowSnapshot s = make_snap();
  char buf[96], head[32];
  for (int m = 0; m < DISP_MODE_NUM; m++) {
    s.mode = (DisplayMode)m;
    CHECK(Telemetry_Format(&s, buf, sizeof(buf)) > 0);
    snprintf(head, sizeof(head), "$ST,%s,", k_name[m]);
    CHECK(strncmp(buf, head, strlen(head)) == 0);
  }
  s.mode = DISP_MODE_NUM;                                     /* 範囲外 */
  CHECK(Telemetry_Format(&s, buf, sizeof(buf)) > 0);
  CHECK(strncmp(buf, "$ST,?,", 6) == 0);
}

static void test_format_buffer_too_small_writes_nothing(void)
{
  FollowSnapshot s = make_snap();
  char buf[96];
  int full = Telemetry_Format(&s, buf, sizeof(buf));
  CHECK(full > 0);

  char small[96];
  memset(small, 'x', sizeof(small));
  CHECK(Telemetry_Format(&s, small, (size_t)full) == -1);     /* NUL の分が足りない */
  CHECK(small[0] == 'x');                                     /* 何も書かない */
  CHECK(Telemetry_Format(&s, small, 10) == -1);
  CHECK(Telemetry_Format(&s, small, 0) == -1);
  CHECK(Telemetry_Format(&s, small, (size_t)full + 1) == full);   /* ちょうど入る */
  CHECK(Telemetry_Format(NULL, small, sizeof(small)) == -1);
  CHECK(Telemetry_Format(&s, NULL, 10) == -1);
}

static void test_format_checksum_matches_body(void)
{
  FollowSnapshot s = make_snap();
  s.mode = DISP_LOST;
  s.theta_rad = 0.333f;
  char buf[96];
  int n = Telemetry_Format(&s, buf, sizeof(buf));
  CHECK(n > 0);
  CHECK(buf[0] == '$');
  CHECK(buf[n - 1] == '\n');
  CHECK(buf[n - 4] == '*');
  unsigned got = 0;
  CHECK(sscanf(buf + n - 3, "%2X", &got) == 1);
  CHECK(got == Telemetry_Checksum(buf + 1, (size_t)(n - 5)));
}

static void test_parse_stop_accepts_valid(void)
{
  CHECK(Telemetry_ParseCommand("$CMD,STOP*7E") == TEL_CMD_STOP);
  CHECK(Telemetry_ParseCommand("$CMD,STOP*7E\n") == TEL_CMD_STOP);
  CHECK(Telemetry_ParseCommand("$CMD,STOP*7E\r\n") == TEL_CMD_STOP);   /* \r を許容 */
  CHECK(Telemetry_ParseCommand("$CMD,STOP*7e\n") == TEL_CMD_STOP);     /* 16 進の小文字も可 */
}

static void test_parse_rejects_invalid(void)
{
  CHECK(Telemetry_ParseCommand(NULL) == TEL_CMD_NONE);
  CHECK(Telemetry_ParseCommand("") == TEL_CMD_NONE);
  CHECK(Telemetry_ParseCommand("\r\n") == TEL_CMD_NONE);
  CHECK(Telemetry_ParseCommand("$CMD,STOP*7F\n") == TEL_CMD_NONE);     /* チェックサム違い */
  CHECK(Telemetry_ParseCommand("CMD,STOP*7E\n") == TEL_CMD_NONE);      /* $ なし */
  CHECK(Telemetry_ParseCommand("$CMD,STOP\n") == TEL_CMD_NONE);        /* * なし */
  CHECK(Telemetry_ParseCommand("$CMD,STOP*7\n") == TEL_CMD_NONE);      /* チェックサムが 1 桁 */
  CHECK(Telemetry_ParseCommand("$CMD,STOP*ZZ\n") == TEL_CMD_NONE);     /* 16 進でない */
  CHECK(Telemetry_ParseCommand("$CMD,STAR*7E\n") == TEL_CMD_NONE);     /* 本体が違う（チェックサムも不一致） */
  CHECK(Telemetry_ParseCommand("$CMD,STOP,*7E\n") == TEL_CMD_NONE);
  CHECK(Telemetry_ParseCommand("$ST,FOLLOW,412,380,395,430,1,-120,150,148*18\n") == TEL_CMD_NONE);  /* 状態の行はコマンドではない */
  CHECK(Telemetry_ParseCommand("$*00") == TEL_CMD_NONE);
}

static void test_parse_unknown_command_with_valid_checksum_is_none(void)
{
  /* チェックサムが正しくても、未知のコマンドは受け付けない（"CMD,GO" の XOR を計算して付ける） */
  char line[32];
  const char *body = "CMD,GO";
  snprintf(line, sizeof(line), "$%s*%02X\n", body, (unsigned)Telemetry_Checksum(body, strlen(body)));
  CHECK(Telemetry_ParseCommand(line) == TEL_CMD_NONE);
}

static void test_parse_too_long_line_is_rejected(void)
{
  char line[200];
  memset(line, 'A', sizeof(line));
  line[0] = '$';
  line[sizeof(line) - 1] = '\0';
  CHECK(Telemetry_ParseCommand(line) == TEL_CMD_NONE);
}

/* 文字列を 1 文字ずつ渡し、最後に返った行（なければ NULL）を返す。途中で行が返ったら count を増やす */
static const char *feed_str(TelRx *rx, const char *s, int *count)
{
  const char *last = NULL;
  for (; *s; s++) {
    const char *l = Telemetry_RxFeed(rx, *s);
    if (l) { last = l; if (count) (*count)++; }
  }
  return last;
}

static void test_rx_assembles_one_line(void)
{
  TelRx rx; Telemetry_RxInit(&rx);
  CHECK(feed_str(&rx, "$CMD,STOP*7E", NULL) == NULL);          /* 改行まではそろわない */
  const char *l = Telemetry_RxFeed(&rx, '\n');
  CHECK(l != NULL);
  CHECK(l != NULL && strcmp(l, "$CMD,STOP*7E") == 0);
  CHECK(l != NULL && Telemetry_ParseCommand(l) == TEL_CMD_STOP);
}

static void test_rx_crlf_is_accepted_by_parser(void)
{
  TelRx rx; Telemetry_RxInit(&rx);
  const char *l = feed_str(&rx, "$CMD,STOP*7E\r\n", NULL);
  CHECK(l != NULL);
  CHECK(l != NULL && Telemetry_ParseCommand(l) == TEL_CMD_STOP);   /* 末尾の \r が付いていても通る */
}

static void test_rx_ignores_garbage_before_dollar(void)
{
  TelRx rx; Telemetry_RxInit(&rx);
  CHECK(feed_str(&rx, "xx\n\r\n", NULL) == NULL);              /* $ を見る前の文字・単独の改行は捨てる */
  const char *l = feed_str(&rx, "abc$CMD,STOP*7E\n", NULL);
  CHECK(l != NULL && Telemetry_ParseCommand(l) == TEL_CMD_STOP);
}

static void test_rx_dollar_restarts_a_broken_line(void)
{
  TelRx rx; Telemetry_RxInit(&rx);
  const char *l = feed_str(&rx, "$CMD,ST$CMD,STOP*7E\n", NULL);   /* 途中で切れた行のあとに、正しい行 */
  CHECK(l != NULL && strcmp(l, "$CMD,STOP*7E") == 0);
}

static void test_rx_two_lines_in_a_row(void)
{
  TelRx rx; Telemetry_RxInit(&rx);
  int count = 0;
  const char *l = feed_str(&rx, "$CMD,GO*00\n$CMD,STOP*7E\n", &count);
  CHECK(count == 2);
  CHECK(l != NULL && Telemetry_ParseCommand(l) == TEL_CMD_STOP);
}

static void test_rx_too_long_line_is_dropped_and_recovers(void)
{
  TelRx rx; Telemetry_RxInit(&rx);
  char big[200];
  memset(big, 'A', sizeof(big));
  big[0] = '$';
  big[sizeof(big) - 1] = '\0';
  int count = 0;
  CHECK(feed_str(&rx, big, &count) == NULL);
  CHECK(Telemetry_RxFeed(&rx, '\n') == NULL);                  /* 長すぎる行は返さない */
  const char *l = feed_str(&rx, "$CMD,STOP*7E\n", NULL);       /* そのあとの正しい行は受け取れる */
  CHECK(l != NULL && Telemetry_ParseCommand(l) == TEL_CMD_STOP);
}

static void test_rx_max_length_line_is_accepted(void)
{
  TelRx rx; Telemetry_RxInit(&rx);
  char line[TEL_MAX_LINE + 4];
  memset(line, 'A', TEL_MAX_LINE);
  line[0] = '$';
  line[TEL_MAX_LINE] = '\r';
  line[TEL_MAX_LINE + 1] = '\n';
  line[TEL_MAX_LINE + 2] = '\0';                               /* 本体 TEL_MAX_LINE-1 文字 + \r\n */
  CHECK(feed_str(&rx, line, NULL) != NULL);
}

int main(void)
{
  RUN(test_checksum_known_values);
  RUN(test_format_normal);
  RUN(test_format_invalid_distance_is_minus_one);
  RUN(test_format_rounding_and_theta_mrad);
  RUN(test_format_out_of_range_values_are_clamped);
  RUN(test_format_all_display_modes);
  RUN(test_format_buffer_too_small_writes_nothing);
  RUN(test_format_checksum_matches_body);
  RUN(test_parse_stop_accepts_valid);
  RUN(test_parse_rejects_invalid);
  RUN(test_parse_unknown_command_with_valid_checksum_is_none);
  RUN(test_parse_too_long_line_is_rejected);
  RUN(test_rx_assembles_one_line);
  RUN(test_rx_crlf_is_accepted_by_parser);
  RUN(test_rx_ignores_garbage_before_dollar);
  RUN(test_rx_dollar_restarts_a_broken_line);
  RUN(test_rx_two_lines_in_a_row);
  RUN(test_rx_too_long_line_is_dropped_and_recovers);
  RUN(test_rx_max_length_line_is_accepted);
  return REPORT();
}
