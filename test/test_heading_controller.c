/* 向き制御（heading_controller.c）の単体テスト。仕様は heading_controller.h、Notion「向き制御 機能モジュール表」。 */
#include "minitest.h"
#include "heading_controller.h"

#define PI_F 3.14159265f

static const HeadParam H = { 0.05f, 50.0f, 30.0f, 0.5f };   /* 不感帯 0.05rad、k 50、速度差の上限 30、theta_max 0.5 */

static UsResult us_est(float x, float y)
{
  UsResult u;
  u.x_mm = x;
  u.y_mm = y;
  u.estimated = 1;
  for (int i = 0; i < US_SENSOR_NUM; i++) u.dist_mm[i] = -1.0f;
  return u;
}

/* 推定できない場合。d[i] が 0 以上のセンサは「検出あり」 */
static UsResult us_noest(float d0, float d1, float d2, float d3)
{
  UsResult u;
  u.x_mm = 0.0f;
  u.y_mm = 0.0f;
  u.estimated = 0;
  u.dist_mm[0] = d0; u.dist_mm[1] = d1; u.dist_mm[2] = d2; u.dist_mm[3] = d3;
  return u;
}

static void test_angle_from_position(void)
{
  float th = 99.0f;
  UsResult u = us_est(0.0f, 100.0f);
  CHECK(Heading_Angle(&u, &H, &th) == 0);
  CHECK_NEAR(th, 0.0f, 1e-6);                 /* 正面 */

  u = us_est(100.0f, 100.0f);
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, PI_F / 4.0f, 1e-4);          /* 右にずれ → 正 */

  u = us_est(-100.0f, 100.0f);
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, -PI_F / 4.0f, 1e-4);         /* 左にずれ → 負 */
}

static void test_angle_without_estimate_uses_detecting_side(void)
{
  float th = 99.0f;
  UsResult u = us_noest(80.0f, -1.0f, -1.0f, -1.0f);          /* 左側（0）だけ */
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, -H.theta_max, 1e-6);

  u = us_noest(-1.0f, 90.0f, -1.0f, -1.0f);                   /* 左側（1）だけ */
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, -H.theta_max, 1e-6);

  u = us_noest(-1.0f, -1.0f, 90.0f, -1.0f);                   /* 右側（2）だけ */
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, H.theta_max, 1e-6);

  u = us_noest(-1.0f, -1.0f, -1.0f, 80.0f);                   /* 右側（3）だけ */
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, H.theta_max, 1e-6);

  u = us_noest(-1.0f, 90.0f, 90.0f, -1.0f);                   /* 両側 → 0 */
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, 0.0f, 1e-6);

  u = us_noest(-1.0f, -1.0f, -1.0f, -1.0f);                   /* どれもなし → 0 */
  Heading_Angle(&u, &H, &th);
  CHECK_NEAR(th, 0.0f, 1e-6);
}

static void test_angle_null_arguments(void)
{
  float th;
  UsResult u = us_est(0.0f, 100.0f);
  CHECK(Heading_Angle(NULL, &H, &th) == -1);
  CHECK(Heading_Angle(&u, NULL, &th) == -1);
  CHECK(Heading_Angle(&u, &H, NULL) == -1);
}

static void test_control_disabled_outputs_zero(void)
{
  HeadOut o = { 9.0f, 9.0f };
  CHECK(Heading_Control(0.3f, 50.0f, 0, &H, &o) == 0);
  CHECK_NEAR(o.left, 0.0f, 1e-6);
  CHECK_NEAR(o.right, 0.0f, 1e-6);
}

static void test_control_deadband_gives_equal_wheels(void)
{
  HeadOut o;
  Heading_Control(0.0f, 50.0f, 1, &H, &o);
  CHECK_NEAR(o.left, 50.0f, 1e-6);
  CHECK_NEAR(o.right, 50.0f, 1e-6);

  Heading_Control(H.dead_rad, 50.0f, 1, &H, &o);              /* 境界ちょうどは不感帯の中 */
  CHECK_NEAR(o.left, 50.0f, 1e-6);
  CHECK_NEAR(o.right, 50.0f, 1e-6);

  Heading_Control(-H.dead_rad, 50.0f, 1, &H, &o);
  CHECK_NEAR(o.left, 50.0f, 1e-6);
  CHECK_NEAR(o.right, 50.0f, 1e-6);
}

static void test_control_target_on_right_speeds_up_left_wheel(void)
{
  HeadOut o;
  Heading_Control(0.2f, 50.0f, 1, &H, &o);                    /* θ > 0（右にずれ）→ 左輪が速い */
  CHECK_NEAR(o.left, 60.0f, 1e-4);                            /* 50 + 50 × 0.2 */
  CHECK_NEAR(o.right, 40.0f, 1e-4);

  Heading_Control(-0.2f, 50.0f, 1, &H, &o);                   /* θ < 0（左にずれ）→ 右輪が速い */
  CHECK_NEAR(o.left, 40.0f, 1e-4);
  CHECK_NEAR(o.right, 60.0f, 1e-4);
}

static void test_control_difference_is_clamped(void)
{
  HeadOut o;
  Heading_Control(1.0f, 50.0f, 1, &H, &o);                    /* 50 × 1.0 = 50 → 上限 30 */
  CHECK_NEAR(o.left, 80.0f, 1e-4);
  CHECK_NEAR(o.right, 20.0f, 1e-4);

  Heading_Control(-1.0f, 50.0f, 1, &H, &o);
  CHECK_NEAR(o.left, 20.0f, 1e-4);
  CHECK_NEAR(o.right, 80.0f, 1e-4);
}

static void test_control_turn_in_place_leaves_negative_to_caller(void)
{
  HeadOut o;
  Heading_Control(0.4f, 0.0f, 1, &H, &o);                     /* base 0：片輪が負になる。0 への制限は呼び出し側（後退禁止） */
  CHECK_NEAR(o.left, 20.0f, 1e-4);
  CHECK_NEAR(o.right, -20.0f, 1e-4);
}

static void test_control_invalid_arguments(void)
{
  HeadOut o;
  HeadParam bad = H;
  CHECK(Heading_Control(0.1f, 10.0f, 1, NULL, &o) == -1);
  CHECK(Heading_Control(0.1f, 10.0f, 1, &H, NULL) == -1);
  bad.k_theta = -1.0f;
  CHECK(Heading_Control(0.1f, 10.0f, 1, &bad, &o) == -3);
  bad = H;
  bad.dead_rad = -0.1f;
  CHECK(Heading_Control(0.1f, 10.0f, 1, &bad, &o) == -3);
  bad = H;
  bad.diff_max = -1.0f;
  CHECK(Heading_Control(0.1f, 10.0f, 1, &bad, &o) == -3);
}

int main(void)
{
  RUN(test_angle_from_position);
  RUN(test_angle_without_estimate_uses_detecting_side);
  RUN(test_angle_null_arguments);
  RUN(test_control_disabled_outputs_zero);
  RUN(test_control_deadband_gives_equal_wheels);
  RUN(test_control_target_on_right_speeds_up_left_wheel);
  RUN(test_control_difference_is_clamped);
  RUN(test_control_turn_in_place_leaves_negative_to_caller);
  RUN(test_control_invalid_arguments);
  return REPORT();
}
