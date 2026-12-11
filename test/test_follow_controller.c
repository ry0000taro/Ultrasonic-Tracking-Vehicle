/* 追従制御（follow_controller.c）の単体テスト。仕様は follow_controller.h、Notion「位置制御 機能モジュール表」。 */
#include "minitest.h"
#include "follow_controller.h"
#include "config.h"

static const FollowParam P = { 100.0f, 5.0f, 0.5f, 500.0f };   /* 追従距離 100、不感帯 5、kp 0.5、上限 500 */

static UsResult us_at(float y_mm, int estimated)
{
  UsResult u;
  u.x_mm = 0.0f;
  u.y_mm = y_mm;
  u.estimated = estimated;
  for (int i = 0; i < US_SENSOR_NUM; i++) u.dist_mm[i] = -1.0f;
  return u;
}

static void test_far_target_moves_forward_proportionally(void)
{
  UsResult u = us_at(200.0f, 1);
  FollowOut o;
  CHECK(Follow_Control(&u, 1U, 500.0f, &P, &o) == 0);
  CHECK_NEAR(o.v_ref, 50.0f, 1e-3);          /* kp × (200 − 100) */
  CHECK(o.arrived == 0U);

  u = us_at(300.0f, 1);
  Follow_Control(&u, 1U, 500.0f, &P, &o);
  CHECK_NEAR(o.v_ref, 100.0f, 1e-3);
}

static void test_deadband_stops_and_reports_arrived(void)
{
  FollowOut o;
  UsResult u = us_at(100.0f, 1);
  CHECK(Follow_Control(&u, 1U, 500.0f, &P, &o) == 0);
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);
  CHECK(o.arrived == 1U);

  u = us_at(105.0f, 1);                      /* 境界（+5mm）は不感帯の中 */
  Follow_Control(&u, 1U, 500.0f, &P, &o);
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);
  CHECK(o.arrived == 1U);

  u = us_at(95.0f, 1);                       /* 境界（−5mm）も不感帯の中 */
  Follow_Control(&u, 1U, 500.0f, &P, &o);
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);
  CHECK(o.arrived == 1U);

  u = us_at(106.0f, 1);                      /* 境界のすぐ外は動く */
  Follow_Control(&u, 1U, 500.0f, &P, &o);
  CHECK_NEAR(o.v_ref, 3.0f, 1e-3);
  CHECK(o.arrived == 0U);
}

static void test_too_close_never_reverses(void)
{
  FollowOut o;
  UsResult u = us_at(60.0f, 1);              /* 近すぎる（偏差 −40） */
  CHECK(Follow_Control(&u, 1U, 500.0f, &P, &o) == 0);
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);           /* 後退しない（D-02） */
  CHECK(o.arrived == 0U);
}

static void test_speed_limit_and_vmax_clamp(void)
{
  FollowOut o;
  UsResult u = us_at(300.0f, 1);             /* 偏差 200 → kp 0.5 で 100 */

  Follow_Control(&u, 1U, 30.0f, &P, &o);     /* 障害物の速度上限 30 */
  CHECK_NEAR(o.v_ref, 30.0f, 1e-3);

  Follow_Control(&u, 1U, 0.0f, &P, &o);      /* 速度上限 0（障害物に接している） */
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);

  FollowParam q = P;
  q.kp = 10.0f;
  q.vmax = 80.0f;
  Follow_Control(&u, 1U, 500.0f, &q, &o);    /* vmax 80 で頭打ち */
  CHECK_NEAR(o.v_ref, 80.0f, 1e-3);
}

static void test_disabled_outputs_zero(void)
{
  FollowOut o;
  UsResult u = us_at(250.0f, 1);
  CHECK(Follow_Control(&u, 0U, 500.0f, &P, &o) == 0);
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);
  CHECK(o.arrived == 0U);
}

static void test_no_estimate_outputs_zero(void)
{
  FollowOut o = { 99.0f, 1U };
  UsResult u = us_at(250.0f, 0);
  CHECK(Follow_Control(&u, 1U, 500.0f, &P, &o) == -2);
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);
  CHECK(o.arrived == 0U);
}

static void test_invalid_arguments(void)
{
  FollowOut o;
  UsResult u = us_at(200.0f, 1);
  CHECK(Follow_Control(NULL, 1U, 500.0f, &P, &o) == -1);
  CHECK(Follow_Control(&u, 1U, 500.0f, NULL, &o) == -1);
  CHECK(Follow_Control(&u, 1U, 500.0f, &P, NULL) == -1);

  FollowParam bad = P;
  bad.kp = -1.0f;
  CHECK(Follow_Control(&u, 1U, 500.0f, &bad, &o) == -3);
  CHECK_NEAR(o.v_ref, 0.0f, 1e-6);
  bad = P;
  bad.deadband_mm = -1.0f;
  CHECK(Follow_Control(&u, 1U, 500.0f, &bad, &o) == -3);
}

/* ---- 障害物の速度上限（SOFT-05）---- */
static float limit(float d0, float d1, float d2, float d3, int nr0, int nr1, int nr2, int nr3)
{
  const float d[US_SENSOR_NUM]  = { d0, d1, d2, d3 };
  const int   nr[US_SENSOR_NUM] = { nr0, nr1, nr2, nr3 };
  return Follow_SpeedLimit(d, nr);
}

static void test_speed_limit_slope(void)
{
  CHECK_NEAR(limit(1000, 100, 200, 1000, 0, 0, 0, 0), 300.0f, 1e-3);   /* 近い方 100 → 5 × (100 − 40) */
  CHECK_NEAR(limit(1000, 200, 100, 1000, 0, 0, 0, 0), 300.0f, 1e-3);   /* 左右が入れ替わっても同じ */
  CHECK_NEAR(limit(1000, 60, 1000, 1000, 0, 0, 0, 0), 100.0f, 1e-3);
}

static void test_speed_limit_zero_at_and_below_stop_distance(void)
{
  CHECK_NEAR(limit(1000, 40, 1000, 1000, 0, 0, 0, 0), 0.0f, 1e-6);
  CHECK_NEAR(limit(1000, 30, 1000, 1000, 0, 0, 0, 0), 0.0f, 1e-6);     /* 負にならない */
}

static void test_speed_limit_capped_at_max(void)
{
  CHECK_NEAR(limit(1000, 140, 1000, 1000, 0, 0, 0, 0), CFG_SPEED_MAX_MMPS, 1e-3);   /* 5 × 100 = 500 */
  CHECK_NEAR(limit(1000, 400, 400, 1000, 0, 0, 0, 0), CFG_SPEED_MAX_MMPS, 1e-3);    /* 500 を超えない */
}

static void test_speed_limit_ignores_outer_and_invalid_sensors(void)
{
  CHECK_NEAR(limit(30, 200, 200, 30, 0, 0, 0, 0), CFG_SPEED_MAX_MMPS, 1e-3);        /* 外側は見ない */
  CHECK_NEAR(limit(1000, 30, 200, 1000, 0, 1, 0, 0), CFG_SPEED_MAX_MMPS, 1e-3);     /* 無応答の内側は見ない（近い方は 200 → 800 → 500） */
  CHECK_NEAR(limit(1000, 10, 100, 1000, 0, 0, 0, 0), 300.0f, 1e-3);                /* 20mm 未満は範囲外で見ない */
  CHECK_NEAR(limit(1000, 100, 100, 1000, 0, 1, 1, 0), CFG_SPEED_MAX_MMPS, 1e-3);   /* 内側が 2 個とも無応答 → 上限なし */
}

int main(void)
{
  RUN(test_far_target_moves_forward_proportionally);
  RUN(test_deadband_stops_and_reports_arrived);
  RUN(test_too_close_never_reverses);
  RUN(test_speed_limit_and_vmax_clamp);
  RUN(test_disabled_outputs_zero);
  RUN(test_no_estimate_outputs_zero);
  RUN(test_invalid_arguments);
  RUN(test_speed_limit_slope);
  RUN(test_speed_limit_zero_at_and_below_stop_distance);
  RUN(test_speed_limit_capped_at_max);
  RUN(test_speed_limit_ignores_outer_and_invalid_sensors);
  return REPORT();
}
