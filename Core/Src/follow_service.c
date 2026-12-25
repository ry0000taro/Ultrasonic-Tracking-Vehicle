/**
  ******************************************************************************
  * @file    follow_service.c
  * @brief   追従サービス（Issue #48）。motor_encoder_test.c のメニュー c から切り出した
  ******************************************************************************
  */
#include "follow_service.h"
#include "drive.h"
#include "lcd.h"
#include "emergency_stop.h"
#include "ultrasonic.h"
#include "speed_controller.h"
#include "state_manager.h"
#include "notify.h"
#include "follow_controller.h"
#include "heading_controller.h"
#include "target_estimator.h"
#include "config.h"
#include "main.h"
#include <string.h>
#include <math.h>

static uint8_t  s_drive;
static uint8_t  s_lcd;

static HeadParam   s_hp;
static FollowParam s_fp;
static SpeedCtrl   s_ctrl[2];

static int32_t  s_cnt_hist[SPD_HIST_NUM][2];
static uint32_t s_tick_hist[SPD_HIST_NUM];
static uint32_t s_hist_n;
static float    s_speed[2];       /* 現在速度 [mm/s] */
static float    s_ref[2];         /* 加速を制限した目標速度 [mm/s]（左右） */
static float    s_duty[2];
static uint32_t s_kick_end[2];    /* この時刻まで始動の強めの duty を出す（0 = 出さない） */

static UsResult  s_us;
static StateOut  s_st;
static StateIn   s_in;
static FollowOut s_fo;
static HeadOut   s_tgt;
static float     s_theta;

static uint32_t  s_t_prev;
static uint32_t  s_t_us;
static int       s_pair_id;
static State     s_prev_state;
static int       s_drawn_mode;    /* 液晶に描いた表示モード。-1 は未描画 */

static FollowSnapshot s_snap;

/* 速度PI・加速制限・速度の履歴を捨てる（止めたとき、時間が飛んだとき） */
static void reset_control(void)
{
  SpeedCtrl_Reset(&s_ctrl[0]);
  SpeedCtrl_Reset(&s_ctrl[1]);
  for (int i = 0; i < 2; i++) {
    s_ref[i] = 0.0f;
    s_duty[i] = 0.0f;
    s_speed[i] = 0.0f;
    s_kick_end[i] = 0U;
  }
  s_hist_n = 0U;
}

int FollowService_Init(uint8_t drive, uint8_t lcd, uint8_t *ok_mask)
{
  s_drive = drive;
  s_lcd   = lcd;

  Motor1_Set(0);
  Motor2_Set(0);

  Ultrasonic_Init();
  uint8_t mask = 0U;
  int check = Ultrasonic_CheckConnection(&mask);
  if (ok_mask != NULL) *ok_mask = mask;

  s_hp = (HeadParam){ HEAD_DEAD_RAD, HEAD_K_THETA, HEAD_DIFF_MAX, HEAD_THETA_MAX };
  s_fp = (FollowParam){ CFG_FOLLOW_DIST_MM, CFG_FOLLOW_DEADBAND_MM, FOLLOW_KP, CFG_SPEED_MAX_MMPS };

  SpeedCtrl_Init(&s_ctrl[0], SPD_KP, SPD_KI, SPD_INTEG_MAX);
  SpeedCtrl_Init(&s_ctrl[1], SPD_KP, SPD_KI, SPD_INTEG_MAX);
  reset_control();

  TargetEst_Reset(HEAD_INIT_Y_MM);
  Encoder1_Reset();
  Encoder2_Reset();
  Notify_Init();
  EmergencyStop_Clear();
  EmergencyStop_Enable(1U);           /* モータ電源 OFF で、モータの出力を 0 にしてラッチする */

  memset(&s_us, 0, sizeof(s_us));
  for (int i = 0; i < US_SENSOR_NUM; i++) s_us.dist_mm[i] = -1.0f;
  memset(&s_in, 0, sizeof(s_in));
  memset(&s_st, 0, sizeof(s_st));
  memset(&s_snap, 0, sizeof(s_snap));
  s_fo.v_ref = 0.0f;
  s_fo.arrived = 0U;
  s_tgt.left = 0.0f;
  s_tgt.right = 0.0f;
  s_theta = 0.0f;
  s_pair_id = 0;
  s_prev_state = STATE_STOP;

  /* 液晶の初期化と最初の描画（約 0.12 秒）を先に済ませ、時刻の基準はそのあとに取る。
   * 先に取ると、最初の Step の dt が 0.1 秒に張り付き、状態管理のタイマーも描画の分だけ進んで始まる */
  s_drawn_mode = -1;
  if (s_lcd) {
    Lcd_Init();
    (void)Notify_Display(DISP_STOP);  /* 起動直後は停止中 */
    s_drawn_mode = (int)DISP_STOP;
  }
  s_snap.mode = DISP_STOP;

  uint32_t now = HAL_GetTick();
  s_t_prev = now;
  s_t_us   = now;
  State_Init(EmergencyStop_PowerOn(), now);
  return check;
}

uint8_t FollowService_Step(uint32_t now)
{
  float dt = (float)(now - s_t_prev) / 1000.0f;
  s_t_prev = now;
  if (dt < 0.001f) dt = 0.001f;               /* 0 にしない（遅れを取り戻して何周も同じ ms に回ったとき） */
  if (dt > 0.1f)   dt = 0.1f;                 /* 長い遅れの後に、加速や積分が一気に進まないようにする */

  /* 超音波：60ms ごとに組を交互に鳴らす */
  if ((int32_t)(now - s_t_us) >= 0) {
    Ultrasonic_Trigger(s_pair_id);
    s_pair_id = (s_pair_id + 1) % US_PAIR_NUM;
    s_t_us += HEAD_US_PERIOD_MS;
  }

  /* 距離 → 位置推定、状態管理 */
  float dist[US_SENSOR_NUM];
  int   no_resp[US_SENSOR_NUM];
  Ultrasonic_GetResult(dist, no_resp);
  (void)TargetEst_Update(dist, no_resp, &s_us);

  s_in.power_on = EmergencyStop_PowerOn();
  s_in.now_ms   = now;
  s_in.est_valid = (uint8_t)(s_us.estimated ? 1U : 0U);
  s_in.x_mm      = s_us.x_mm;
  s_in.y_mm      = s_us.y_mm;
  for (int i = 0; i < US_SENSOR_NUM; i++) { s_in.dist_mm[i] = dist[i]; s_in.no_resp[i] = no_resp[i]; }
  State_Update(&s_in, &s_st);
  if (s_prev_state == STATE_STOP && s_st.state == STATE_FOLLOW) EmergencyStop_Clear();   /* 追従の開始で、ラッチを解除する */
  s_prev_state = s_st.state;
  Notify_Buzzer(s_st.display_mode, now);
  s_snap.mode = s_st.display_mode;

  /* 表示モードが変わった周期：モータを止めて、制御の状態を捨ててから描く（描画の間、制御は止まる）。
   * 描いた周期は、他の処理をせずに戻る（次の周期で、新しい時刻と距離から改めて判定する） */
  if (s_lcd && (int)s_st.display_mode != s_drawn_mode) {
    Motor1_Set(0);
    Motor2_Set(0);
    reset_control();
    int to_follow   = (s_st.display_mode == DISP_FOLLOW || s_st.display_mode == DISP_FOLLOW_OBSTACLE);
    int from_follow = (s_drawn_mode == (int)DISP_FOLLOW || s_drawn_mode == (int)DISP_FOLLOW_OBSTACLE);
    if (to_follow && !from_follow) {
      Lcd_Init();                                /* モータ電源 ON の直後に液晶が誤動作して FOLLOW が出ないことがあるため、停止中・見失い・緊急停止から追従に入るとき初期化し直す（約 0.4 秒） */
    }
    if (Notify_Display(s_st.display_mode)) {
      s_drawn_mode = (int)s_st.display_mode;     /* SPI が失敗したら描画済みにせず、次の周期でやり直す */
    }
    uint32_t after = HAL_GetTick();
    s_t_prev = after;                          /* 止まっていた時間を dt に入れない */
    s_t_us   = after;                          /* 超音波の発火が遅れた分を、連続で取り戻さない */
    /* 内部の制御の状態は reset_control() で 0 にした。ログ用の値も、前の周期のまま残さずにそろえる
     * （走っているのに duty だけ 0、という行を出さない）。距離・位置・向きは速度や duty と関係しないので、前の周期の値のまま */
    s_snap.v_ref = 0.0f;
    for (int i = 0; i < 2; i++) {
      s_snap.ref[i]   = 0.0f;
      s_snap.speed[i] = 0.0f;
      s_snap.duty[i]  = 0.0f;
    }
    return 1U;
  }

  /* 動かしてよいのは、DRIVE モードで、追従中で、障害物停止でなく、緊急停止中でないときだけ */
  uint8_t run = (s_drive && s_st.state == STATE_FOLLOW && s_st.enable && !EmergencyStop_IsActive()) ? 1U : 0U;

  /* 位置P → 目標速度 v*（障害物の速度上限つき）→ 向き制御で左右に分ける */
  float vlim = Follow_SpeedLimit(dist, no_resp);
  (void)Follow_Control(&s_us, run, vlim, &s_fp, &s_fo);
  Heading_Angle(&s_us, &s_hp, &s_theta);
  Heading_Control(s_theta, s_fo.v_ref, run, &s_hp, &s_tgt);
  if (s_fo.v_ref <= 0.0f) {
    s_tgt.left  = 0.0f;                       /* 見失い（位置を推定できない）・到達中は、向き制御の速度差でも動かない */
    s_tgt.right = 0.0f;
  }

  /* 現在速度（窓の長さは SPD_HIST_NUM x 周期） */
  const float mm_per_count[2] = { MM_PER_COUNT_1, MM_PER_COUNT_2 };
  const int   motor_sign[2]   = { POS_MOTOR1_SIGN, POS_MOTOR2_SIGN };
  int32_t cnt[2] = { Encoder1_Get(), Encoder2_Get() };
  for (uint32_t i = SPD_HIST_NUM - 1U; i > 0U; i--) {
    s_cnt_hist[i][0] = s_cnt_hist[i - 1U][0];
    s_cnt_hist[i][1] = s_cnt_hist[i - 1U][1];
    s_tick_hist[i]   = s_tick_hist[i - 1U];
  }
  s_cnt_hist[0][0] = cnt[0];
  s_cnt_hist[0][1] = cnt[1];
  s_tick_hist[0]   = now;
  if (s_hist_n < SPD_HIST_NUM) s_hist_n++;
  if (s_hist_n >= SPD_HIST_NUM) {
    float window_s = (float)(s_tick_hist[0] - s_tick_hist[SPD_HIST_NUM - 1U]) / 1000.0f;
    for (int i = 0; i < 2; i++) {
      float d = (float)(s_cnt_hist[0][i] - s_cnt_hist[SPD_HIST_NUM - 1U][i]) * mm_per_count[i];
      if (window_s > 0.0f) s_speed[i] = fabsf(d) / window_s;   /* 窓が 0 のときは前回の値を保つ（inf・NaN を作らない） */
    }
#if !POS_USE_ENC2
    s_speed[1] = s_speed[0];
#endif
  }

  /* 左右それぞれ：目標速度（0 以上、上限 CFG_SPEED_MAX_MMPS）→ 加速制限 → 速度 PI → duty */
  const float tgt_lr[2] = { s_tgt.left, s_tgt.right };
  for (int i = 0; i < 2; i++) {
    float t = tgt_lr[i];
    if (t < 0.0f) t = 0.0f;
    if (t > CFG_SPEED_MAX_MMPS) t = CFG_SPEED_MAX_MMPS;

    float prev_ref = s_ref[i];
    if (s_ref[i] < t) {
      s_ref[i] += SPD_ACCEL_MMPS2 * dt;
      if (s_ref[i] > t) s_ref[i] = t;
    } else {
      s_ref[i] = t;                                   /* 減速は制限しない */
    }

    float out;
    if (!run || s_ref[i] <= 0.0f) {
      out = 0.0f;                                     /* 動かさない・目標 0：出力 0（積分も捨てる） */
      SpeedCtrl_Reset(&s_ctrl[i]);
      s_kick_end[i] = 0U;
    } else {
      if (prev_ref <= 0.0f && t >= FOLLOW_KICK_MIN_MMPS) s_kick_end[i] = now + SPD_KICK_MS;   /* 止まっていた輪が動き出すとき、始動の強めの duty（目標がごく小さいときは出さない） */
      if (t < FOLLOW_KICK_MIN_MMPS) s_kick_end[i] = 0U;   /* 始動中に目標が下限を下回ったら、始動の duty を解除して PI に戻す */
      if (s_kick_end[i] != 0U && (int32_t)(now - s_kick_end[i]) < 0) {
        out = SPD_KICK_DUTY;
        SpeedCtrl_Reset(&s_ctrl[i]);
        s_ctrl[i].integ = SPD_KICK_DUTY / SPD_KI;     /* PI へ切り替わる瞬間に duty が落ちないようにする */
      } else {
        out = SpeedCtrl_Update(&s_ctrl[i], s_ref[i] - s_speed[i], dt);
      }
    }
    if (out < 0.0f)         out = 0.0f;               /* 後退はしない */
    if (out > SPD_DUTY_MAX) out = SPD_DUTY_MAX;
    s_duty[i] = out;
  }
  /* 毎周期、必ず出す（止めるときも 0 を出す。Motor_Set は緊急停止を見ないので、ここで 0 にする） */
  /* 緊急停止の確認と PWM の書き込みを一体にする（割り込みが 0 にした直後に、計算済みの duty で上書きしない）。
   * 書き込み中に停止が保留されたら、再開後に割り込み側が 0 にする */
  __disable_irq();
  if (EmergencyStop_IsActive()) {
    Motor1_Set(0);
    Motor2_Set(0);
  } else {
    Motor1_Set((int16_t)(motor_sign[0] * (int)(s_duty[0] + 0.5f)));
    Motor2_Set((int16_t)(motor_sign[1] * (int)(s_duty[1] + 0.5f)));
  }
  __enable_irq();

  /* 直近の値（ログ用） */
  for (int i = 0; i < 4; i++) s_snap.dist_mm[i] = s_us.dist_mm[i];
  s_snap.estimated = s_us.estimated;
  s_snap.y_mm      = s_us.y_mm;
  s_snap.theta_rad = s_theta;
  s_snap.v_lim     = vlim;
  s_snap.v_ref     = s_fo.v_ref;
  for (int i = 0; i < 2; i++) {
    s_snap.ref[i]   = s_ref[i];
    s_snap.speed[i] = s_speed[i];
    s_snap.duty[i]  = s_duty[i];
  }
  return 0U;
}

void FollowService_Stop(void)
{
  Motor1_Set(0);
  Motor2_Set(0);
  Notify_BuzzerOff();
  EmergencyStop_Enable(0U);
  EmergencyStop_Clear();
}

const FollowSnapshot *FollowService_Snapshot(void)
{
  return &s_snap;
}
