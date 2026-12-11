/* 速度PID制御器（speed_controller.c）と位置P制御器（position_controller.c）の単体テスト。 */
#include "minitest.h"
#include "speed_controller.h"
#include "position_controller.h"

static void test_pi_output_is_kp_e_plus_ki_integral(void)
{
  SpeedCtrl c;
  SpeedCtrl_Init(&c, 0.05f, 1.0f, 0.0f, 90.0f, 0.05f);
  CHECK_NEAR(c.integ, 0.0f, 1e-9);

  float out = SpeedCtrl_Update(&c, 100.0f, 0.01f);            /* 積分 = 100 × 0.01 = 1 */
  CHECK_NEAR(out, 0.05 * 100.0 + 1.0 * 1.0, 1e-4);           /* 5 + 1 = 6 */

  out = SpeedCtrl_Update(&c, 100.0f, 0.01f);                  /* 積分 = 2 */
  CHECK_NEAR(out, 5.0 + 2.0, 1e-4);
}

static void test_integral_term_is_clamped_both_signs(void)
{
  SpeedCtrl c;
  SpeedCtrl_Init(&c, 0.0f, 1.0f, 0.0f, 90.0f, 0.05f);                      /* kp 0 にして積分項だけを見る */
  float out = 0.0f;
  for (int i = 0; i < 10000; i++) out = SpeedCtrl_Update(&c, 100.0f, 0.01f);
  CHECK_NEAR(out, 90.0f, 1e-3);                               /* ki × 積分 が 90 で止まる（アンチワインドアップ） */

  SpeedCtrl_Init(&c, 0.0f, 1.0f, 0.0f, 90.0f, 0.05f);
  for (int i = 0; i < 10000; i++) out = SpeedCtrl_Update(&c, -100.0f, 0.01f);
  CHECK_NEAR(out, -90.0f, 1e-3);
}

static void test_windup_recovers_quickly_after_saturation(void)
{
  SpeedCtrl c;
  SpeedCtrl_Init(&c, 0.0f, 1.0f, 0.0f, 90.0f, 0.05f);
  for (int i = 0; i < 10000; i++) (void)SpeedCtrl_Update(&c, 100.0f, 0.01f);   /* 長く飽和させる */
  float out = SpeedCtrl_Update(&c, -100.0f, 0.1f);                              /* 偏差が逆になる */
  CHECK(out < 90.0f);                                                           /* 上限に張り付いたままにならない */
  CHECK_NEAR(out, 80.0f, 1e-3);                                                 /* 90 − 100 × 0.1 */
}

static void test_reset_clears_integral(void)
{
  SpeedCtrl c;
  SpeedCtrl_Init(&c, 0.05f, 1.0f, 0.0f, 90.0f, 0.05f);
  (void)SpeedCtrl_Update(&c, 50.0f, 0.1f);
  CHECK(c.integ > 0.0f);
  SpeedCtrl_Reset(&c);
  CHECK_NEAR(c.integ, 0.0f, 1e-9);
  CHECK_NEAR(SpeedCtrl_Update(&c, 0.0f, 0.01f), 0.0f, 1e-9);
}

static void test_ki_zero_is_pure_proportional(void)
{
  SpeedCtrl c;
  SpeedCtrl_Init(&c, 0.5f, 0.0f, 0.0f, 90.0f, 0.05f);                      /* ki = 0 でも、0 での割り算が起きない */
  CHECK_NEAR(SpeedCtrl_Update(&c, 20.0f, 0.01f), 10.0f, 1e-4);
  CHECK_NEAR(SpeedCtrl_Update(&c, -20.0f, 0.01f), -10.0f, 1e-4);
}

static void test_derivative_term(void)
{
  SpeedCtrl c;
  SpeedCtrl_Init(&c, 0.0f, 0.0f, 0.01f, 90.0f, 0.05f);        /* D だけを見る */
  CHECK_NEAR(SpeedCtrl_Update(&c, 100.0f, 0.01f), 0.0f, 1e-9); /* 1 回目は前回がないので 0（始動で跳ねない） */

  /* 偏差が 100 → 110（+1000 mm/s^2）。ローパス：alpha = 0.01 / (0.05 + 0.01) */
  float out = SpeedCtrl_Update(&c, 110.0f, 0.01f);
  CHECK_NEAR(out, 0.01 * (0.01 / 0.06) * 1000.0, 1e-4);

  for (int i = 0; i < 200; i++) out = SpeedCtrl_Update(&c, 110.0f, 0.01f);   /* 偏差が一定 → 微分は 0 に戻る */
  CHECK_NEAR(out, 0.0f, 1e-3);

  SpeedCtrl_Reset(&c);                                         /* Reset で履歴も消える */
  CHECK_NEAR(SpeedCtrl_Update(&c, 500.0f, 0.01f), 0.0f, 1e-9);
}

static void test_kd_zero_is_pi(void)
{
  SpeedCtrl c;
  SpeedCtrl_Init(&c, 0.05f, 1.0f, 0.0f, 90.0f, 0.05f);
  float integ = 0.0f;
  for (int i = 0; i < 50; i++)
  {
    float e = (float)(i % 7) * 10.0f - 20.0f;                  /* 偏差が大きく変化しても、kd = 0 なら PI の式と同じ */
    integ += e * 0.01f;
    CHECK_NEAR(SpeedCtrl_Update(&c, e, 0.01f), 0.05 * e + 1.0 * integ, 1e-4);
  }
}

static void test_position_p(void)
{
  PosCtrl p;
  PosCtrl_Init(&p, 0.2f);
  CHECK_NEAR(PosCtrl_Update(&p, 100.0f), 20.0f, 1e-4);        /* 偏差 100mm → 20 */
  CHECK_NEAR(PosCtrl_Update(&p, -50.0f), -10.0f, 1e-4);
  CHECK_NEAR(PosCtrl_Update(&p, 0.0f), 0.0f, 1e-9);
  PosCtrl_Reset(&p);                                          /* P 制御では何も起きない */
  CHECK_NEAR(PosCtrl_Update(&p, 10.0f), 2.0f, 1e-4);
}

int main(void)
{
  RUN(test_pi_output_is_kp_e_plus_ki_integral);
  RUN(test_integral_term_is_clamped_both_signs);
  RUN(test_windup_recovers_quickly_after_saturation);
  RUN(test_reset_clears_integral);
  RUN(test_ki_zero_is_pure_proportional);
  RUN(test_derivative_term);
  RUN(test_kd_zero_is_pi);
  RUN(test_position_p);
  return REPORT();
}
