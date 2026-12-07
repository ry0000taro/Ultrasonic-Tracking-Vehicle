/* 位置推定（target_estimator.c）の単体テスト。仕様は target_estimator.h。
 * センサの x 座標は target_estimator.c の s_sensor_x（仮の値）と同じ値を、ここにも書いている。
 * US-06 でセンサ位置を実測して変えたら、ここも合わせること。 */
#include "minitest.h"
#include "target_estimator.h"

static const float SENSOR_X[US_SENSOR_NUM] = { -130.0f, -50.0f, 50.0f, 130.0f };

/* 点 (X, Y) にいる対象から、各センサまでの距離を求める（センサは y = 0 の線上） */
static void dist_to(float X, float Y, float d[US_SENSOR_NUM])
{
  for (int i = 0; i < US_SENSOR_NUM; i++) {
    float dx = X - SENSOR_X[i];
    d[i] = sqrtf(dx * dx + Y * Y);
  }
}

static void no_resp_none(int nr[US_SENSOR_NUM])
{
  for (int i = 0; i < US_SENSOR_NUM; i++) nr[i] = 0;
}

static void test_estimates_front_target(void)
{
  float d[US_SENSOR_NUM];
  int   nr[US_SENSOR_NUM];
  UsResult u;
  dist_to(0.0f, 100.0f, d);
  no_resp_none(nr);

  TargetEst_Reset(100.0f);
  CHECK(TargetEst_Update(d, nr, &u) == 0);
  CHECK(u.estimated == 1);
  CHECK_NEAR(u.x_mm, 0.0f, 1.0);
  CHECK_NEAR(u.y_mm, 100.0f, 1.0);
}

static void test_estimates_offset_targets(void)
{
  const float pts[][2] = { { 40.0f, 150.0f }, { -60.0f, 120.0f }, { 20.0f, 250.0f }, { -30.0f, 80.0f } };
  for (unsigned k = 0; k < sizeof(pts) / sizeof(pts[0]); k++) {
    float d[US_SENSOR_NUM];
    int   nr[US_SENSOR_NUM];
    UsResult u;
    dist_to(pts[k][0], pts[k][1], d);
    no_resp_none(nr);

    TargetEst_Reset(100.0f);
    int r = TargetEst_Update(d, nr, &u);
    CHECK(r == 0);
    CHECK_NEAR(u.x_mm, pts[k][0], 2.0);
    CHECK_NEAR(u.y_mm, pts[k][1], 2.0);
  }
}

static void test_right_target_has_positive_x(void)
{
  float d[US_SENSOR_NUM];
  int   nr[US_SENSOR_NUM];
  UsResult u;
  dist_to(60.0f, 130.0f, d);
  no_resp_none(nr);
  TargetEst_Reset(100.0f);
  CHECK(TargetEst_Update(d, nr, &u) == 0);
  CHECK(u.x_mm > 0.0f);                                       /* 右 = X が正 */
}

static void test_uses_two_nearest_sensors_and_marks_invalid(void)
{
  float d[US_SENSOR_NUM];
  int   nr[US_SENSOR_NUM];
  UsResult u;
  dist_to(0.0f, 100.0f, d);
  no_resp_none(nr);
  nr[0] = 1;                                                  /* 外側左は応答なし */
  d[3] = 301.0f;                                              /* 外側右は検出範囲（300mm）の外 */

  TargetEst_Reset(100.0f);
  CHECK(TargetEst_Update(d, nr, &u) == 0);
  CHECK_NEAR(u.dist_mm[0], -1.0f, 1e-6);                      /* 無効は -1 */
  CHECK(u.dist_mm[1] > 0.0f);
  CHECK(u.dist_mm[2] > 0.0f);
  CHECK_NEAR(u.dist_mm[3], -1.0f, 1e-6);
  CHECK(TargetEst_AnyValid(&u) == 1);
}

static void test_range_boundaries(void)
{
  float d[US_SENSOR_NUM] = { 20.0f, 300.0f, 300.1f, 19.9f };
  int   nr[US_SENSOR_NUM] = { 0, 0, 0, 0 };
  UsResult u;
  TargetEst_Reset(100.0f);
  (void)TargetEst_Update(d, nr, &u);
  CHECK(u.dist_mm[0] > 0.0f);                                 /* 20mm ちょうどは有効 */
  CHECK(u.dist_mm[1] > 0.0f);                                 /* 300mm ちょうどは有効 */
  CHECK_NEAR(u.dist_mm[2], -1.0f, 1e-6);                      /* 300mm 超は無効 */
  CHECK_NEAR(u.dist_mm[3], -1.0f, 1e-6);                      /* 20mm 未満は無効 */
}

static void test_fewer_than_two_valid_sensors_is_not_estimated(void)
{
  float d[US_SENSOR_NUM] = { 150.0f, 150.0f, 150.0f, 150.0f };
  int   nr[US_SENSOR_NUM] = { 1, 0, 1, 1 };                   /* 有効は 1 個だけ */
  UsResult u;
  TargetEst_Reset(100.0f);
  CHECK(TargetEst_Update(d, nr, &u) == -1);
  CHECK(u.estimated == 0);
  CHECK(TargetEst_AnyValid(&u) == 1);                         /* 推定できなくても、検出はある */

  nr[1] = 1;                                                  /* 0 個 */
  CHECK(TargetEst_Update(d, nr, &u) == -1);
  CHECK(u.estimated == 0);
  CHECK(TargetEst_AnyValid(&u) == 0);
}

static void test_circles_that_do_not_intersect_are_not_estimated(void)
{
  float d[US_SENSOR_NUM] = { 300.0f, 20.0f, 20.0f, 300.0f };  /* 内側 2 個が 20mm、間は 100mm → 円が交わらない */
  int   nr[US_SENSOR_NUM] = { 0, 0, 0, 0 };
  UsResult u;
  TargetEst_Reset(100.0f);
  CHECK(TargetEst_Update(d, nr, &u) == -1);
  CHECK(u.estimated == 0);
}

static void test_null_arguments(void)
{
  float d[US_SENSOR_NUM] = { 100.0f, 100.0f, 100.0f, 100.0f };
  int   nr[US_SENSOR_NUM] = { 0, 0, 0, 0 };
  UsResult u;
  CHECK(TargetEst_Update(NULL, nr, &u) == -2);
  CHECK(TargetEst_Update(d, NULL, &u) == -2);
  CHECK(TargetEst_Update(d, nr, NULL) == -2);
}

int main(void)
{
  RUN(test_estimates_front_target);
  RUN(test_estimates_offset_targets);
  RUN(test_right_target_has_positive_x);
  RUN(test_uses_two_nearest_sensors_and_marks_invalid);
  RUN(test_range_boundaries);
  RUN(test_fewer_than_two_valid_sensors_is_not_estimated);
  RUN(test_circles_that_do_not_intersect_are_not_estimated);
  RUN(test_null_arguments);
  return REPORT();
}
