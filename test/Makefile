# パソコン上で動かす単体テスト用の Makefile（Issue #49）
#
# ハードウェア（HAL）に触らない関数だけを、パソコンの gcc でビルドして実行する。
# マイコン用のビルドは、ルートの Makefile（arm-none-eabi-gcc）が別にある。
#
#   make -C test        ... 全部のテストをビルドして実行する（失敗が 1 つでもあれば make が失敗する）
#   make -C test clean  ... build/ を消す
#
# 新しいテストを足すときは、test_xxx.c を書き、下の TESTS に名前を足し、test_xxx_SRCS に対象の .c を書く。

CC     ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -O0 -g
INC    := -I. -I../Core/Inc
SRC    := ../Core/Src
BUILD  := build

TESTS := test_state_manager test_follow_controller test_heading_controller \
         test_speed_controller test_target_estimator test_telemetry

test_state_manager_SRCS    := state_manager.c
test_follow_controller_SRCS := follow_controller.c position_controller.c
test_heading_controller_SRCS := heading_controller.c
test_speed_controller_SRCS := speed_controller.c position_controller.c
test_target_estimator_SRCS := target_estimator.c
test_telemetry_SRCS := telemetry.c

.PHONY: test build clean
test: build
	@for t in $(TESTS); do echo "=== $$t"; ./$(BUILD)/$$t || exit 1; done; echo "All tests passed."

build: $(addprefix $(BUILD)/,$(TESTS))

define TEST_RULE
$$(BUILD)/$(1): $(1).c minitest.h $$(addprefix $$(SRC)/,$$($(1)_SRCS)) $$(wildcard ../Core/Inc/*.h)
	@mkdir -p $$(BUILD)
	$$(CC) $$(CFLAGS) $$(INC) -o $$@ $(1).c $$(addprefix $$(SRC)/,$$($(1)_SRCS)) -lm
endef
$(foreach t,$(TESTS),$(eval $(call TEST_RULE,$(t))))

clean:
	rm -rf $(BUILD)
