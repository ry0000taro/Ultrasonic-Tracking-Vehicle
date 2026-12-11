# 単体テスト(パソコン上で動かす)

マイコン(HAL)に触らない関数だけを、パソコンの `gcc` でビルドして実行します。実機は要りません。
実機の確認は、これまでどおり `Core/Src/motor_encoder_test.c` のメニューで行います。

## 実行

```bash
make -C test        # 全部ビルドして実行(失敗が 1 つでもあれば make が失敗する)
make -C test clean
```

CI(`.github/workflows/test.yml`)でも、push と PR のたびに同じコマンドを実行します。

## 今あるテスト

| ファイル | 対象 | 主な内容 |
|---|---|---|
| `test_state_manager.c` | `state_manager.c` | 起動直後は停止、OFF→ON で開始、電源 OFF で緊急停止、見失い 1 秒、障害物停止のヒステリシス(40mm/50mm)、要因の保持 |
| `test_follow_controller.c` | `follow_controller.c` | 位置P(偏差×Kp)、不感帯 ±5mm、後退しない、速度上限、障害物の速度上限(5×(d−40)) |
| `test_heading_controller.c` | `heading_controller.c` | θ の符号、不感帯、速度差の上限、片側だけ検出のとき |
| `test_speed_controller.c` | `speed_controller.c`、`position_controller.c` | PI の出力、積分の上限(アンチワインドアップ)、リセット |
| `test_target_estimator.c` | `target_estimator.c` | 既知の位置から作った距離で位置を復元、検出範囲(20〜300mm)、有効なセンサが 2 個未満 |

## 書き方

`minitest.h` は最小のヘッダです(フレームワークは使わない)。

```c
#include "minitest.h"
#include "follow_controller.h"

static void test_xxx(void)
{
  CHECK(a == b);                  // 失敗しても続けて数える
  CHECK_NEAR(x, 1.0f, 0.01f);     // 浮動小数点は許容誤差つきで比べる
}

int main(void) { RUN(test_xxx); return REPORT(); }
```

新しいテストを足すときは、`test/Makefile` の `TESTS` に名前を足し、`test_xxx_SRCS` に対象の `.c` を書きます。

## 書くときの方針

- 状態・判定・制御の関数は、HAL を呼ばず、入力と時刻を引数で受け取る形にする(テストしやすくなる)
- 時刻は `HAL_GetTick()` を直接呼ばず、引数 `now_ms` で渡す(「1 秒たった」を一瞬で再現できる)
- 境界(ちょうど・1 つ手前・1 つ先)を狙う。例: 障害物 40mm、見失い 1000ms、不感帯 ±5mm
- ここにないもの(`ultrasonic.c`、`lcd.c`、`emergency_stop.c`、`notify.c`、モータ・エンコーダ)は、HAL に触るため実機で確認する
