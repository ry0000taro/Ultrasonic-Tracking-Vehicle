/**
  ******************************************************************************
  * @file    state_manager.c
  * @brief   状態管理（追従中／停止中）と、見失い・障害物の判定（Issue #37）
  ******************************************************************************
  */
#include "state_manager.h"
#include "config.h"

/* センサ番号 0:外側左 1:内側左 2:内側右 3:外側右（ultrasonic.h）。障害物は内側 2 個で見る */
#define INNER_LEFT   1
#define INNER_RIGHT  2

static State     s_state;
static StopCause s_cause;
static uint8_t   s_prev_power;
static uint8_t   s_obstacle;
static uint32_t  s_last_seen_ms;     /* 最後にどれかのセンサが対象を検出した時刻 */

void State_Init(uint8_t power_on, uint32_t now_ms)
{
  s_state        = STATE_STOP;
  s_cause        = CAUSE_NONE;
  s_prev_power   = power_on ? 1U : 0U;
  s_obstacle     = 0U;
  s_last_seen_ms = now_ms;
}

/* 距離が有効（応答あり、かつ測定範囲内）なら 1 */
static int is_valid(const StateIn *in, int i)
{
  return (!in->no_resp[i]) && (in->dist_mm[i] >= US_RANGE_MIN_MM) && (in->dist_mm[i] <= US_RANGE_MAX_MM);
}

/* 対象検出：4個のどれかが、有効な距離で CFG_DETECT_MAX_MM 以内を検出していたら 1（US-03） */
static int detected_now(const StateIn *in)
{
  for (int i = 0; i < US_SENSOR_NUM; i++) {
    if (is_valid(in, i) && in->dist_mm[i] <= CFG_DETECT_MAX_MM) {
      return 1;
    }
  }
  return 0;
}

/* 見失い判定：対象を検出していたら、その時刻を覚える。1 を返すと見失い */
static int lost_judge(const StateIn *in)
{
  if (detected_now(in)) {
    s_last_seen_ms = in->now_ms;
  }
  return (in->now_ms - s_last_seen_ms) >= CFG_LOST_TIME_MS;
}

/* 内側 2 個のうち、有効なものの近い方の距離を near_mm に入れる。有効なセンサがあれば 1、なければ 0 */
static int inner_nearest(const StateIn *in, float *near_mm)
{
  float near = 1.0e9f;
  int   any = 0;
  const int inner[2] = { INNER_LEFT, INNER_RIGHT };
  for (int k = 0; k < 2; k++) {
    if (is_valid(in, inner[k])) {
      any = 1;
      if (in->dist_mm[inner[k]] < near) near = in->dist_mm[inner[k]];
    }
  }
  *near_mm = near;
  return any;
}

/* 障害物検知：内側 2 個の近い方で、停止（CFG_OBSTACLE_STOP_MM 以下）と解除（CFG_OBSTACLE_RESUME_MM 超）に
 * 差をつける（ヒステリシス）。有効なセンサがない間は、いまの状態を保つ（遠ざかったと確認できないので、
 * 障害物停止を解除しない）。センサが外れたままなら停止し続ける（安全側） */
static void obstacle_detect(const StateIn *in)
{
  float near_mm = 1.0e9f;
  int   any = inner_nearest(in, &near_mm);

  if (!any) {
    /* 保持 */
  } else if (!s_obstacle && near_mm <= CFG_OBSTACLE_STOP_MM) {
    s_obstacle = 1U;
  } else if (s_obstacle && near_mm > CFG_OBSTACLE_RESUME_MM) {
    s_obstacle = 0U;
  }
}

static DisplayMode derive_display_mode(State state, StopCause cause, uint8_t obstacle)
{
  if (state == STATE_FOLLOW) {
    return obstacle ? DISP_FOLLOW_OBSTACLE : DISP_FOLLOW;
  }
  switch (cause) {
    case CAUSE_EMERGENCY: return DISP_EMERGENCY;
    case CAUSE_LOST:      return DISP_LOST;
    default:              return DISP_STOP;       /* 要因なし、拘束（表示は未実装） */
  }
}

void State_Update(const StateIn *in, StateOut *out)
{
  uint8_t power_on = in->power_on ? 1U : 0U;
  uint8_t rising   = (power_on && !s_prev_power) ? 1U : 0U;
  s_prev_power = power_on;

  if (s_state == STATE_FOLLOW) {
    if (!power_on) {                               /* 追従中にモータ電源が切れた */
      s_state = STATE_STOP;
      s_cause = CAUSE_EMERGENCY;
      s_obstacle = 0U;
    } else if (lost_judge(in)) {                   /* 見失った */
      s_state = STATE_STOP;
      s_cause = CAUSE_LOST;
      s_obstacle = 0U;
    } else {
      obstacle_detect(in);
    }
  } else if (rising) {                             /* 停止中に OFF→ON になった → 追従を開始する */
    s_state        = STATE_FOLLOW;
    s_cause        = CAUSE_NONE;
    s_obstacle     = 0U;
    s_last_seen_ms = in->now_ms;                   /* 見失いの時間は、開始した時刻から数える */
    obstacle_detect(in);                           /* 開始の瞬間に近い物があれば、最初の出力から障害物停止にする */
  }

  out->state         = s_state;
  out->stop_cause    = s_cause;
  out->ctrl_mode     = CTRL_MODE_FOLLOW;
  out->obstacle_stop = (s_state == STATE_FOLLOW) ? s_obstacle : 0U;
  out->enable        = (s_state == STATE_FOLLOW && !s_obstacle) ? 1U : 0U;
  out->display_mode  = derive_display_mode(s_state, s_cause, out->obstacle_stop);
  out->target_detected = (uint8_t)detected_now(in);   /* 停止中も更新する（起動直後に対象を認識できているかの確認用） */
  {
    float near_mm = 0.0f;
    out->obstacle_detected = (inner_nearest(in, &near_mm) && near_mm <= CFG_OBSTACLE_STOP_MM) ? 1U : 0U;   /* 瞬時値（確認用） */
  }
}

const char *State_DisplayModeName(DisplayMode m)
{
  switch (m) {
    case DISP_STOP:            return "STOP";
    case DISP_FOLLOW:          return "FOLLOW";
    case DISP_FOLLOW_OBSTACLE: return "FOLLOW+OBSTACLE";
    case DISP_LOST:            return "STOP(LOST)";
    case DISP_EMERGENCY:       return "STOP(EMERGENCY)";
    default:                   return "?";
  }
}
