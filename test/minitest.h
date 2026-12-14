/**
  ******************************************************************************
  * @file    minitest.h
  * @brief   単体テスト用の最小のヘッダ（フレームワークなし。assert の代わりに、失敗しても続けて数える）
  *
  * 使い方:
  *   static void test_xxx(void) { CHECK(a == b); CHECK_NEAR(x, 1.0f, 0.01f); }
  *   int main(void) { RUN(test_xxx); return REPORT(); }
  * 失敗が 1 つでもあれば REPORT() が 1 を返し、プロセスが異常終了する（make / CI が失敗になる）。
  ******************************************************************************
  */
#ifndef MINITEST_H
#define MINITEST_H

#include <stdio.h>
#include <math.h>

static int g_checks = 0;
static int g_failed = 0;

#define CHECK(cond) \
  do { \
    g_checks++; \
    if (!(cond)) { g_failed++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
  } while (0)

#define CHECK_NEAR(actual, expected, eps) \
  do { \
    double a_ = (double)(actual), e_ = (double)(expected); \
    g_checks++; \
    if (!(fabs(a_ - e_) <= (double)(eps))) { \
      g_failed++; \
      printf("  FAIL %s:%d: %s = %g, expected %g (+-%g)\n", __FILE__, __LINE__, #actual, a_, e_, (double)(eps)); \
    } \
  } while (0)

#define RUN(fn) \
  do { printf("[RUN ] %s\n", #fn); fn(); } while (0)

#define REPORT() \
  (printf("%d checks, %d failed\n", g_checks, g_failed), (g_failed ? 1 : 0))

#endif /* MINITEST_H */
