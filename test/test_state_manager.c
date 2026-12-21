/* 状態管理（state_manager.c）の単体テスト。仕様は state_manager.h、config.h の CFG_* を参照。 */
#include "minitest.h"
#include "state_manager.h"
#include "config.h"

#define FAR_MM   1000.0f    /* 検出範囲（CFG_DETECT_MAX_MM = 300）の外。応答はある */

/* 1 周期ぶんの入力を作って State_Update を呼ぶ。inner は内側センサ（1、2）の距離、outer は外側（0、3）の距離。
 * 負の値は「応答なし」 */
static StateOut step(uint8_t power_on, uint32_t now_ms, float outer_l, float inner_l, float inner_r, float outer_r)
{
  StateIn  in = {0};                                /* est_valid=0（位置なし）にしておく。位置の急変は別の関数で試す */
  StateOut out;
  const float d[US_SENSOR_NUM] = { outer_l, inner_l, inner_r, outer_r };
  in.power_on = power_on;
  in.now_ms   = now_ms;
  for (int i = 0; i < US_SENSOR_NUM; i++) {
    in.no_resp[i] = (d[i] < 0.0f) ? 1 : 0;
    in.dist_mm[i] = (d[i] < 0.0f) ? 0.0f : d[i];
  }
  State_Update(&in, &out);
  return out;
}

/* 全部遠い（対象なし） */
static StateOut step_none(uint8_t power_on, uint32_t now_ms)
{
  return step(power_on, now_ms, FAR_MM, FAR_MM, FAR_MM, FAR_MM);
}

/* 内側左 100mm に対象がいる（検出あり、障害物ではない） */
static StateOut step_target(uint8_t power_on, uint32_t now_ms)
{
  return step(power_on, now_ms, FAR_MM, 100.0f, FAR_MM, FAR_MM);
}

/* 電源 OFF から始めて OFF→ON で追従中にする。戻り値は追従中の StateOut。now_ms は進める */
static StateOut start_following(uint32_t *now_ms)
{
  State_Init(0U, *now_ms);
  (void)step_none(0U, *now_ms);
  *now_ms += 10U;
  return step_target(1U, *now_ms);
}

static void test_boot_is_stopped(void)
{
  State_Init(0U, 0U);
  StateOut o = step_none(0U, 10U);
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_NONE);
  CHECK(o.display_mode == DISP_STOP);
  CHECK(o.enable == 0U);
  CHECK(o.obstacle_stop == 0U);
}

static void test_power_off_to_on_starts_following(void)
{
  uint32_t t = 0U;
  StateOut o = start_following(&t);
  CHECK(o.state == STATE_FOLLOW);
  CHECK(o.stop_cause == CAUSE_NONE);
  CHECK(o.display_mode == DISP_FOLLOW);
  CHECK(o.enable == 1U);
}

static void test_power_already_on_at_boot_does_not_start(void)
{
  State_Init(1U, 0U);
  StateOut o = step_target(1U, 10U);
  CHECK(o.state == STATE_STOP);                 /* 起動時にすでに ON でも開始しない（INP-01） */
  o = step_target(1U, 2000U);
  CHECK(o.state == STATE_STOP);

  (void)step_target(0U, 2010U);                 /* OFF → ON で開始する */
  o = step_target(1U, 2020U);
  CHECK(o.state == STATE_FOLLOW);
}

static void test_power_off_while_following_is_emergency(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  t += 10U;
  StateOut o = step_target(0U, t);
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_EMERGENCY);
  CHECK(o.display_mode == DISP_EMERGENCY);
  CHECK(o.enable == 0U);

  t += 10U;
  o = step_target(1U, t);                       /* 電源を戻すと、OFF→ON の変化で再開する */
  CHECK(o.state == STATE_FOLLOW);
  CHECK(o.stop_cause == CAUSE_NONE);
}

static void test_lost_after_lost_time(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);                    /* t = 10。ここで最後に検出した */
  const uint32_t t_seen = t;

  StateOut o = step_none(1U, t_seen + CFG_LOST_TIME_MS - 1U);
  CHECK(o.state == STATE_FOLLOW);               /* 1ms 足りない */

  o = step_none(1U, t_seen + CFG_LOST_TIME_MS);
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_LOST);
  CHECK(o.display_mode == DISP_LOST);
}

static void test_detection_resets_lost_timer(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  (void)step_target(1U, t + 500U);              /* 500ms 後にまた検出 → 時間の数え直し */
  StateOut o = step_none(1U, t + 500U + CFG_LOST_TIME_MS - 1U);
  CHECK(o.state == STATE_FOLLOW);
  o = step_none(1U, t + 500U + CFG_LOST_TIME_MS);
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_LOST);
}

static void test_detect_range_boundary(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  const uint32_t t0 = t;

  /* CFG_DETECT_MAX_MM（300）ちょうどは検出あり。超えたら検出なし */
  (void)step(1U, t0 + 900U, CFG_DETECT_MAX_MM, FAR_MM, FAR_MM, FAR_MM);
  StateOut o = step_none(1U, t0 + 900U + CFG_LOST_TIME_MS - 1U);
  CHECK(o.state == STATE_FOLLOW);

  o = step(1U, t0 + 900U + CFG_LOST_TIME_MS, CFG_DETECT_MAX_MM + 1.0f, FAR_MM, FAR_MM, FAR_MM);
  CHECK(o.state == STATE_STOP);
}

static void test_target_detected_flag_in_stop_state(void)
{
  State_Init(0U, 0U);
  StateOut o = step_none(0U, 10U);
  CHECK(o.state == STATE_STOP);
  CHECK(o.target_detected == 0U);               /* 起動直後、対象なし */

  o = step_target(0U, 20U);
  CHECK(o.state == STATE_STOP);                 /* 停止中は検出しても開始しない */
  CHECK(o.target_detected == 1U);               /* だが対象は認識している */

  o = step(0U, 30U, CFG_DETECT_MAX_MM, FAR_MM, FAR_MM, FAR_MM);
  CHECK(o.target_detected == 1U);               /* 境界ちょうどは検出あり */
  o = step(0U, 40U, CFG_DETECT_MAX_MM + 1.0f, FAR_MM, FAR_MM, FAR_MM);
  CHECK(o.target_detected == 0U);
  o = step(0U, 50U, -1.0f, -1.0f, -1.0f, -1.0f);
  CHECK(o.target_detected == 0U);               /* 応答なしは検出なし */
  o = step(0U, 60U, US_RANGE_MIN_MM, FAR_MM, FAR_MM, FAR_MM);
  CHECK(o.target_detected == 1U);               /* 有効範囲の下限ちょうどは検出あり */
  o = step(0U, 70U, US_RANGE_MIN_MM - 1.0f, FAR_MM, FAR_MM, FAR_MM);
  CHECK(o.target_detected == 0U);               /* 有効範囲の下限未満は、近くても検出なし（範囲外） */
}

static void test_obstacle_detected_flag_in_stop_state(void)
{
  State_Init(0U, 0U);
  StateOut o = step(0U, 10U, FAR_MM, 100.0f, FAR_MM, FAR_MM);
  CHECK(o.obstacle_detected == 0U);             /* 100mm は障害物ではない */
  o = step(0U, 20U, FAR_MM, CFG_OBSTACLE_STOP_MM, FAR_MM, FAR_MM);
  CHECK(o.state == STATE_STOP);
  CHECK(o.obstacle_detected == 1U);             /* 停止中でも、内側が停止距離以下なら検出あり（境界を含む） */
  CHECK(o.obstacle_stop == 0U);                 /* 停止の判断（obstacle_stop）は追従中だけ */
  o = step(0U, 30U, FAR_MM, FAR_MM, CFG_OBSTACLE_STOP_MM + 1.0f, FAR_MM);
  CHECK(o.obstacle_detected == 0U);
  o = step(0U, 40U, 10.0f, FAR_MM, FAR_MM, 10.0f);
  CHECK(o.obstacle_detected == 0U);             /* 外側（0、3）は障害物の判定に使わない */
  o = step(0U, 50U, FAR_MM, -1.0f, -1.0f, FAR_MM);
  CHECK(o.obstacle_detected == 0U);             /* 応答なしは検出なし */
}

/* 位置（X, Y）つきで 1 周期ぶんの入力を作る。距離は対象が正面にいる想定（検出あり）で固定 */
static StateOut step_pos(uint8_t power_on, uint32_t now_ms, uint8_t est_valid, float x, float y)
{
  StateIn  in = {0};
  StateOut out;
  for (int i = 0; i < US_SENSOR_NUM; i++) { in.dist_mm[i] = 100.0f; in.no_resp[i] = 0; }
  in.power_on  = power_on;
  in.now_ms    = now_ms;
  in.est_valid = est_valid;
  in.x_mm      = x;
  in.y_mm      = y;
  State_Update(&in, &out);
  return out;
}

/* 位置を 10ms ごとに与えて、追従中にする。最後の時刻を返す */
static uint32_t start_following_with_pos(float x, float y)
{
  State_Init(0U, 0U);
  (void)step_pos(0U, 0U, 1U, x, y);
  (void)step_pos(1U, 10U, 1U, x, y);              /* OFF→ON：追従を開始する（このとき位置の基準は取り直しになる） */
  (void)step_pos(1U, 20U, 1U, x, y);              /* 次の周期で、基準（t=20）を取る */
  return 20U;
}

static void test_position_jump_flag(void)
{
  uint32_t t = start_following_with_pos(0.0f, 100.0f);
  StateOut o = step_pos(1U, t + 10U, 1U, 0.0f, 100.0f);
  CHECK(o.position_jump == 0U);

  /* 基準（t=20。追従の開始の次の周期で取る）から WINDOW_MS 後に、CFG_LOST_JUMP_MM を超えて動く */
  o = step_pos(1U, t + CFG_LOST_JUMP_WINDOW_MS, 1U, 0.0f, 100.0f + CFG_LOST_JUMP_MM + 10.0f);
  CHECK(o.position_jump == 1U);                    /* 確認用の表示は、停止の設定に関わらず出る */

  o = step_pos(1U, t + CFG_LOST_JUMP_WINDOW_MS + 10U, 1U, 0.0f, 100.0f + CFG_LOST_JUMP_MM + 10.0f);
  CHECK(o.position_jump == 1U);                    /* 保持時間のあいだは 1 のまま */
  o = step_pos(1U, t + CFG_LOST_JUMP_WINDOW_MS + CFG_LOST_JUMP_HOLD_MS, 1U, 0.0f, 100.0f + CFG_LOST_JUMP_MM + 10.0f);
  CHECK(o.position_jump == 0U);                    /* 急変の検出から HOLD_MS ちょうど経った時刻で 0（保持は、その時刻の手前まで） */
}

static void test_position_jump_small_move_is_not_jump(void)
{
  uint32_t t = start_following_with_pos(0.0f, 100.0f);
  StateOut o = step_pos(1U, t + CFG_LOST_JUMP_WINDOW_MS, 1U, 0.0f, 100.0f + CFG_LOST_JUMP_MM - 10.0f);
  CHECK(o.position_jump == 0U);                    /* しきい値より小さな動きは急変ではない */
  CHECK(o.state == STATE_FOLLOW);
}

static void test_position_jump_not_compared_within_window(void)
{
  uint32_t t = start_following_with_pos(0.0f, 100.0f);
  StateOut o = step_pos(1U, t + CFG_LOST_JUMP_WINDOW_MS - 10U, 1U, 0.0f, 100.0f + 5.0f * CFG_LOST_JUMP_MM);
  CHECK(o.position_jump == 0U);                    /* 比べる間隔に達していない周期では、比べない */
}

static void test_position_jump_no_estimate_is_ignored(void)
{
  uint32_t t = start_following_with_pos(0.0f, 100.0f);
  StateOut o = step_pos(1U, t + CFG_LOST_JUMP_WINDOW_MS, 0U, 0.0f, 100.0f + 5.0f * CFG_LOST_JUMP_MM);
  CHECK(o.position_jump == 0U);                    /* 位置がない（est_valid=0）間は判定しない */
  CHECK(o.state == STATE_FOLLOW);
}

static void test_position_jump_stale_reference_is_reseeded(void)
{
  uint32_t t = start_following_with_pos(0.0f, 100.0f);
  /* 位置が取れない時間が RESEED_MS を超えたあとの最初の位置は、古い基準と比べず、基準にする */
  StateOut o = step_pos(1U, t + CFG_LOST_JUMP_RESEED_MS + 50U, 1U, 0.0f, 100.0f + 5.0f * CFG_LOST_JUMP_MM);
  CHECK(o.position_jump == 0U);
}

static void test_position_jump_in_stop_state_is_shown_but_does_not_start(void)
{
  State_Init(0U, 0U);
  (void)step_pos(0U, 0U, 1U, 0.0f, 100.0f);
  (void)step_pos(0U, 10U, 1U, 0.0f, 100.0f);
  StateOut o = step_pos(0U, CFG_LOST_JUMP_WINDOW_MS + 10U, 1U, 0.0f, 100.0f + 5.0f * CFG_LOST_JUMP_MM);
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_NONE);               /* 停止中は、急変しても停止要因を付けない */
  CHECK(o.position_jump == 1U);                    /* 確認用の表示は停止中も出る */
}

static void test_position_jump_lost_only_when_enabled(void)
{
  uint32_t t = start_following_with_pos(0.0f, 100.0f);
  StateOut o = step_pos(1U, t + CFG_LOST_JUMP_WINDOW_MS, 1U, 0.0f, 100.0f + 5.0f * CFG_LOST_JUMP_MM);
#if CFG_LOST_JUMP_ENABLE
  CHECK(o.state == STATE_STOP);                    /* 急変で見失い（対象は検出していても止まる） */
  CHECK(o.stop_cause == CAUSE_LOST);
  CHECK(o.display_mode == DISP_LOST);
#else
  CHECK(o.state == STATE_FOLLOW);                  /* 無効のときは、急変しても止まらない */
  CHECK(o.stop_cause == CAUSE_NONE);
#endif
}

static void test_no_response_counts_as_not_detected(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step(1U, t + CFG_LOST_TIME_MS, -1.0f, -1.0f, -1.0f, -1.0f);   /* 4個とも応答なし */
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_LOST);
}

static void test_restart_after_lost_needs_power_cycle(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step_none(1U, t + CFG_LOST_TIME_MS);
  CHECK(o.state == STATE_STOP);

  o = step_target(1U, t + CFG_LOST_TIME_MS + 1000U);   /* 電源が ON のままでは再開しない（対象が見えても） */
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_LOST);

  (void)step_target(0U, t + CFG_LOST_TIME_MS + 1010U);
  o = step_target(1U, t + CFG_LOST_TIME_MS + 1020U);
  CHECK(o.state == STATE_FOLLOW);
  CHECK(o.stop_cause == CAUSE_NONE);
}

static void test_lost_time_counts_from_restart(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step_none(1U, t + CFG_LOST_TIME_MS);
  CHECK(o.state == STATE_STOP);

  const uint32_t t_off = t + CFG_LOST_TIME_MS + 5000U;
  (void)step_none(0U, t_off);
  o = step_none(1U, t_off + 10U);                      /* 再開。対象は見えていない */
  CHECK(o.state == STATE_FOLLOW);
  o = step_none(1U, t_off + 10U + CFG_LOST_TIME_MS - 1U);
  CHECK(o.state == STATE_FOLLOW);                      /* 停止前の時刻からではなく、再開の時刻から数える */
  o = step_none(1U, t_off + 10U + CFG_LOST_TIME_MS);
  CHECK(o.state == STATE_STOP);
}

static void test_power_off_during_lost_keeps_lost_cause(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  (void)step_none(1U, t + CFG_LOST_TIME_MS);
  StateOut o = step_none(0U, t + CFG_LOST_TIME_MS + 10U);
  CHECK(o.state == STATE_STOP);
  CHECK(o.stop_cause == CAUSE_LOST);                   /* 最初の要因を保つ */
  CHECK(o.display_mode == DISP_LOST);
}

static void test_obstacle_stop_and_hysteresis(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);

  StateOut o = step(1U, t += 10U, FAR_MM, 51.0f, FAR_MM, FAR_MM);
  CHECK(o.obstacle_stop == 0U);                        /* 51mm はまだ止まらない */
  CHECK(o.enable == 1U);

  o = step(1U, t += 10U, FAR_MM, CFG_OBSTACLE_STOP_MM, FAR_MM, FAR_MM);
  CHECK(o.obstacle_stop == 1U);                        /* 50mm 以下で停止 */
  CHECK(o.state == STATE_FOLLOW);                      /* 状態は追従中のまま（D-05） */
  CHECK(o.enable == 0U);
  CHECK(o.display_mode == DISP_FOLLOW_OBSTACLE);

  o = step(1U, t += 10U, FAR_MM, 55.0f, FAR_MM, FAR_MM);
  CHECK(o.obstacle_stop == 1U);                        /* 50mm と 60mm の間は、停止のまま（ヒステリシス） */

  o = step(1U, t += 10U, FAR_MM, CFG_OBSTACLE_RESUME_MM, FAR_MM, FAR_MM);
  CHECK(o.obstacle_stop == 1U);                        /* 60mm ちょうどはまだ解除しない（超えたら解除） */

  o = step(1U, t += 10U, FAR_MM, CFG_OBSTACLE_RESUME_MM + 1.0f, FAR_MM, FAR_MM);
  CHECK(o.obstacle_stop == 0U);
  CHECK(o.enable == 1U);
  CHECK(o.display_mode == DISP_FOLLOW);
}

static void test_obstacle_uses_nearer_inner_sensor(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step(1U, t += 10U, FAR_MM, 100.0f, 30.0f, FAR_MM);   /* 内側右が 30mm */
  CHECK(o.obstacle_stop == 1U);
}

static void test_obstacle_ignores_outer_sensors(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step(1U, t += 10U, 30.0f, 100.0f, FAR_MM, 30.0f);    /* 外側は 30mm でも障害物としない */
  CHECK(o.obstacle_stop == 0U);
  CHECK(o.state == STATE_FOLLOW);
}

static void test_obstacle_released_without_valid_inner_sensor(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step(1U, t += 10U, FAR_MM, 30.0f, FAR_MM, FAR_MM);
  CHECK(o.obstacle_stop == 1U);
  o = step(1U, t += 10U, 100.0f, -1.0f, -1.0f, FAR_MM);             /* 内側が 2 個とも応答なし → 解除 */
  CHECK(o.obstacle_stop == 0U);
}

static void test_obstacle_cleared_when_stopped(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step(1U, t += 10U, FAR_MM, 30.0f, FAR_MM, FAR_MM);
  CHECK(o.obstacle_stop == 1U);

  o = step(0U, t += 10U, FAR_MM, 30.0f, FAR_MM, FAR_MM);            /* 電源 OFF */
  CHECK(o.state == STATE_STOP);
  CHECK(o.obstacle_stop == 0U);                                      /* 停止中は障害物停止ではない */
  CHECK(o.display_mode == DISP_EMERGENCY);

  (void)step(1U, t += 10U, FAR_MM, 100.0f, FAR_MM, FAR_MM);         /* 再開 */
  o = step(1U, t += 10U, FAR_MM, 100.0f, FAR_MM, FAR_MM);
  CHECK(o.state == STATE_FOLLOW);
  CHECK(o.obstacle_stop == 0U);
}

static void test_obstacle_does_not_cause_lost(void)
{
  uint32_t t = 0U;
  (void)start_following(&t);
  StateOut o = step(1U, t += 10U, FAR_MM, 30.0f, FAR_MM, FAR_MM);   /* 近くの対象は「検出あり」 */
  CHECK(o.obstacle_stop == 1U);
  o = step(1U, t + 5000U, FAR_MM, 30.0f, FAR_MM, FAR_MM);
  CHECK(o.state == STATE_FOLLOW);                                    /* 障害物が近いだけでは見失いにならない */
}

static void test_display_mode_names(void)
{
  for (int m = 0; m < (int)DISP_MODE_NUM; m++) {
    const char *n = State_DisplayModeName((DisplayMode)m);
    CHECK(n != NULL && n[0] != '?');
  }
  CHECK(State_DisplayModeName(DISP_MODE_NUM)[0] == '?');
}

int main(void)
{
  RUN(test_boot_is_stopped);
  RUN(test_power_off_to_on_starts_following);
  RUN(test_power_already_on_at_boot_does_not_start);
  RUN(test_power_off_while_following_is_emergency);
  RUN(test_lost_after_lost_time);
  RUN(test_detection_resets_lost_timer);
  RUN(test_detect_range_boundary);
  RUN(test_no_response_counts_as_not_detected);
  RUN(test_restart_after_lost_needs_power_cycle);
  RUN(test_lost_time_counts_from_restart);
  RUN(test_power_off_during_lost_keeps_lost_cause);
  RUN(test_obstacle_stop_and_hysteresis);
  RUN(test_obstacle_uses_nearer_inner_sensor);
  RUN(test_obstacle_ignores_outer_sensors);
  RUN(test_obstacle_released_without_valid_inner_sensor);
  RUN(test_obstacle_cleared_when_stopped);
  RUN(test_obstacle_does_not_cause_lost);
  RUN(test_target_detected_flag_in_stop_state);
  RUN(test_obstacle_detected_flag_in_stop_state);
  RUN(test_position_jump_flag);
  RUN(test_position_jump_small_move_is_not_jump);
  RUN(test_position_jump_not_compared_within_window);
  RUN(test_position_jump_no_estimate_is_ignored);
  RUN(test_position_jump_stale_reference_is_reseeded);
  RUN(test_position_jump_in_stop_state_is_shown_but_does_not_start);
  RUN(test_position_jump_lost_only_when_enabled);
  RUN(test_display_mode_names);
  return REPORT();
}
