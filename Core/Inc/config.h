/**
  ******************************************************************************
  * @file    config.h
  * @brief   設定変数（調整する数値）を1か所に集めたヘッダ（Issue #43、D-06）
  *
  * 評価の場や実機の調整で書き換える値は、ここだけを見れば分かるようにする。
  * 変更したらビルドして書き込む。ピンやタイマ周期（PWM_PERIOD など）は、ここに置かず、
  * main.h / CubeMX 生成コード / 各ドライバに残す。
  *
  * 注意：3章の MM_PER_COUNT_*、POS_MOTOR*_SIGN、POS_USE_ENC2 は、配線と校正で決まる値で、
  * 評価の場で速度や距離を変えるときには触らない。POS_MOTOR*_SIGN を間違えるとモータが逆に回る。
  * 評価の場で書き換えるのは、1章と2章の CFG_* だけ。
  *
  * 仕様の出どころ: docs/requirements_by_part.md（D-06、D-15、R28、R29、SOFT-xx）。
  * 「仮」と書いてある値は実機で調整して確定する（SOFT-15）。
  * 表中の単位: 距離 [mm]、速度 [mm/s]、時間 [ms]、角度 [rad]、duty [%]。
  ******************************************************************************
  */
#ifndef CONFIG_H
#define CONFIG_H

/* ============================================================
   1. 追従・停止・見失い（R40〜R42、SOFT-03、SOFT-05、SOFT-06）
   ============================================================ */
#define CFG_FOLLOW_DIST_MM      100.0f  /* 追従距離（R40）。対象との距離をこの値に保つ */
#define CFG_FOLLOW_DEADBAND_MM  5.0f    /* 追従の不感帯 ±[mm]（SOFT-03）。偏差がこの範囲なら動かない */
#define CFG_OBSTACLE_STOP_MM    50.0f   /* 障害物停止：内側センサの近い方がこれ以下で停止（R41、SOFT-05）。基準はセンサ面で、前端基準の 20mm 補正は未実装（US-03） */
#define CFG_OBSTACLE_RESUME_MM  60.0f   /* 障害物停止の解除：これを超えたら解除（SOFT-05） */
#define CFG_DETECT_MAX_MM       300.0f  /* 対象を検出したとみなす距離の上限。見失い判定にも使う（US-03） */
#define CFG_LOST_TIME_MS        1000U   /* 4個とも検出できない状態がこれだけ続いたら停止（R42、SOFT-06） */
#define CFG_OBSTACLE_SLOPE      5.0f    /* 障害物の速度上限の傾き [mm/s / mm]（= 1/s）。上限 = 傾き × (距離 − 停止距離)（SOFT-05） */
#define FOLLOW_KP               0.5f    /* 追従の位置Pゲイン [mm/s / mm]（仮。Issue #48 で実機調整）。偏差 100mm（距離 200mm）で 50 mm/s */
#define FOLLOW_KICK_MIN_MMPS    10.0f   /* 始動の強めの duty を出す、目標速度の下限 [mm/s]。これ未満の小さな目標では出さない（不感帯のすぐ外で通り過ぎるのを防ぐ） */

/* 見失い判定のもう一つの方式：位置（X, Y）が急に動いたら見失い（対象がほかの物に入れ替わった、反射で飛んだ、など）。
 * 時間による見失い（CFG_LOST_TIME_MS）とは別に動き、どちらかが成り立てば見失い（停止要因は同じ「見失い」）。
 * 位置は 60ms ごと（各センサは 120ms ごと）にしか更新されないので、WINDOW_MS 前の位置と比べる。値はすべて仮（実機で調整）。 */
#ifndef CFG_LOST_JUMP_ENABLE
#define CFG_LOST_JUMP_ENABLE    0       /* 1: 位置の急変を見失いにする / 0: 判定の結果（StateOut.position_jump）を出すだけで、停止はしない */
#endif
#define CFG_LOST_JUMP_MM        150.0f  /* この距離 [mm] より大きく動いたら急変（仮） */
#define CFG_LOST_JUMP_WINDOW_MS 120U    /* 比べる間隔 [ms]。この時間たつごとに、前の位置と比べる */
#define CFG_LOST_JUMP_RESEED_MS 500U    /* 位置が取れない時間がこれを超えたら、比べずに基準を取り直す [ms]（古い位置と比べない） */
#define CFG_LOST_JUMP_HOLD_MS   1000U   /* 急変を検出したあと、StateOut.position_jump を 1 に保つ時間 [ms]（表示用） */

/* 1: 起動したらシリアルの入力を待たず、メニュー d（本番実行）をそのまま始める。デバッガでの単独動作の確認用。
 *    開始はモータ電源の OFF→ON のまま。超音波の接続確認に失敗したら、成功するまでやり直す。'q' では止まらない（止めるのはモータ電源の OFF）。
 *    ビルド時に -DCFG_AUTORUN_PRODUCTION=1 でも指定できる */
#ifndef CFG_AUTORUN_PRODUCTION
#define CFG_AUTORUN_PRODUCTION  0
#endif

/* 周期（Notion「関数一覧」7章。SOFT-13 で実行コンテキストを決めるまでは、メインループで回す） */
#define CFG_STATE_LOOP_MS       10U     /* 状態管理・見失い・障害物の判定・ブザーの周期 [ms] */
#define CFG_DISPLAY_LOOP_MS     100U    /* 液晶の表示モード確認の周期 [ms]（描くのは変化したときだけ。LCD-06） */

/* 暫定の回避策: 1 なら、表示を切り替える前に毎回 Lcd_Init() をやり直す（約 0.4 秒余計にかかり、その間モータは止まる）。
 * 実機（メニュー b・d）で、これがないと 2 枚目以降（FOLLOW など）が出なかった。液晶コントローラの初期化が
 * 最初の描画のあとで消えているらしい。電源・リセット線の原因が分かって直せたら 0 に戻す。 */
#define CFG_LCD_REINIT_BEFORE_DRAW  1

/* ブザー（R44、BZ-02〜BZ-04）。障害物停止の値は仮（D-10：実機で聞いて決める） */
#define CFG_BUZZER_STOP_ON_MS       1000U   /* 停止中（見失い・緊急停止を含む）：ON の時間 */
#define CFG_BUZZER_STOP_OFF_MS      1000U   /* 同：OFF の時間 */
#define CFG_BUZZER_OBSTACLE_ON_MS   2000U   /* 障害物停止：ON の時間（停止中より遅い） */
#define CFG_BUZZER_OBSTACLE_OFF_MS  2000U   /* 同：OFF の時間 */

/* ============================================================
   2. 走行速度・直進距離（R28、R29、SOFT-07、SOFT-09）
   ============================================================ */
#define CFG_TARGET_SPEED_MMPS   0.0f    /* 設定速度（R28、INP-02）。評価で指定された値を入れる。0 のままでは動かない。TODO: 値は指定待ち */
#define CFG_SPEED_MAX_MMPS      500.0f  /* 速度の上限（R12。0.5 m/s） */
#define CFG_ACCEL_MAX_MMPS2     300.0f  /* 加速度の上限（MOT-04、SOFT-07。0.3 m/s^2） */
#define CFG_TRAVEL_DISTANCE_MM  0.0f    /* 直進距離（R29、INP-03、D-12 A案）。TODO: 値は指定待ち。SOFT-09 の実装時に使う */

/* ============================================================
   3. エンコーダ・モータの向き（ENC-02、ENC-03、ENC-08）
   ============================================================ */
#define MM_PER_COUNT_1     0.0283f  /* 右（Encoder2）と同じ値にそろえた（2026-12-18）。左右の車輪は同じ寸法のため。以前は実測換算で 0.0267 だった */
#define MM_PER_COUNT_2     0.0283f  /* 実測で換算（同上、Encoder2）。画面 510 mm・実測 370 mm → 0.039 x 370 / 510 */
#define POS_MOTOR1_SIGN   -1        /* Motor1 の出力の向き。+1 の duty で逆に進んだため -1（正の duty で前進するなら +1） */
#define POS_MOTOR2_SIGN   -1        /* 同上（Motor2） */
#define POS_USE_ENC2       1        /* 1: Encoder2 で右輪の距離・速度を測る / 0: Encoder2 未接続の間、左（Encoder1）の値だけで左右とも制御する（右の距離・速度は左と同じ値を表示）。位置制御（Test 5）と速度制御（Test 6）で共通 */

/* ============================================================
   4. 位置制御（Test 5, Issue #31）
   ============================================================ */
#define POS_KP             1.0f    /* 比例ゲイン [duty % / mm]。応答を速くするための探し直し（2026-12-18）。実機ログから作ったモデルで、停止時間が最短かつ最終偏差 |e|<=10mm になる組を探した。前の候補: 限界感度法 PID は 53.8/667/1.09（倍率 0.01）、最適化 PID は 18.0/0.2/1.75（倍率 0.01） */
#define POS_KI             0.05f   /* 積分ゲイン [duty % / (mm·s)]。0 = 積分なし */
#define POS_KD             0.1f    /* 微分ゲイン [duty % / (mm/s)]。0 = 微分なし */
#define POS_GAIN_SCALE     1.0f    /* 上の KP/KI/KD に共通でかける倍率。1.0 = 上の値をそのまま使う（2026-12-18 の探し直しで、実効ゲインを直接 POS_KP/KI/KD に書く形にした）。0.01 にすると、レポート表1-4 の値 x100 x 0.01 で試せる */
#define POS_INTEG_MAX      50.0f   /* 積分項の上限 [duty %]（アンチワインドアップ） */
#define POS_DEADBAND_MM    5.0f     /* 残り偏差がこれ以下で止める [mm] */
#define POS_DUTY_MIN       20.0f    /* 走行中に出す最小 duty [%]（仮）。これ未満だと動き続けられず、目標の手前で止まる */
#define POS_DUTY_MAX       100.0f   /* 位置制御テストで出す duty の上限 [%]。ゲイン比較のため、制限をなくして出力の上限（Motor_Set の PWM_DUTY_MAX = 100）にした。元の値は 50 */
#define POS_KICK_DUTY      30.0f    /* 始動時に出す強めの duty [%]（静止摩擦に勝つため。仮） */
#define POS_KICK_MS        150U     /* 始動の強めの duty を出す時間 [ms]（仮） */
#define POS_TARGET_MAX_MM  2000     /* 入力できる目標距離の上限 [mm] */
#define POS_LOOP_MS        50U      /* 制御周期 [ms] */

/* ============================================================
   5. 速度制御（Test 6, Issue #33）。MM_PER_COUNT_1/2 と POS_MOTOR1/2_SIGN は上と共通
   ============================================================ */
#define SPD_TARGET_MAX_MMPS 60      /* 入力できる目標速度の上限 [mm/s]。暫定：duty 90% で約 63 mm/s までしか出なかったため。MM_PER_COUNT を実測してから見直す（設計書は最大 0.5 m/s） */
#define SPD_KP              0.05f   /* 比例ゲイン [duty % / (mm/s)]（仮） */
#define SPD_KI              1.00f   /* 積分ゲイン [duty % / (mm/s·s)]（仮）。0.30 では目標へ約 5 秒かかり遅かったため上げた */
#define SPD_INTEG_MAX       90.0f   /* 積分項の上限 [duty %]（仮）。500 mm/s で走り続けるのに必要な duty（約 70〜80 %）を積分項が出せる大きさ */
#define SPD_DUTY_MAX        90.0f   /* 速度制御テストで出す duty の上限 [%]。500 mm/s は無負荷で約 70 %、荷重で約 80 % 必要（設計書）。100 %まで使い切らず余裕を残す */
#define SPD_ACCEL_MMPS2     CFG_ACCEL_MAX_MMPS2 /* 目標速度の加速の制限 [mm/s^2]（0.3 m/s^2） */
#define SPD_LOOP_MS         10U     /* 制御周期 [ms]（設計書は 1 ms。テストでは 10 ms） */
#define SPD_HIST_NUM        6U      /* 速度を求めるために保存するカウントの件数（窓 = (件数-1) x 周期 = 50 ms） */
#define SPD_KICK_DUTY       30.0f   /* 始動時に出す強めの duty [%]（位置制御テストと同じ） */
#define SPD_KICK_MS         150U    /* 始動の強めの duty を出す時間 [ms] */
#define SPD_BAND_RATIO      0.10f   /* 目標速度に「達した」とみなす範囲（目標の ±10 %） */
#define SPD_HOLD_MS         4000U   /* 目標速度に達してから止めるまでの時間 [ms] */
#define SPD_PRINT_MS        20U     /* 表示（CSV）の間隔 [ms]。1 行は約 30 文字で送信に約 3 ms かかるので、制御周期（10 ms）を超えない範囲で短くする */
#define SPD_RAW_NUM         1000U   /* 生データ（毎周期の時刻・左のカウント・duty）の保存件数。10 ms 周期で 10 秒分 */

/* ============================================================
   6. 向き制御（メニュー a, Issue #41）。速度制御（SPD_*）と MM_PER_COUNT_1/2・POS_MOTOR1/2_SIGN を共用する。
   左 = Motor1 + Encoder1、右 = Motor2 + Encoder2（ENC-08：左右の対応は要確認）。
   下の HEAD_* は TODO(SOFT-15)：すべて仮の値。実機で調整する。
   ============================================================ */
#define HEAD_DEAD_RAD       0.05f   /* 不感帯 [rad]（約 3°） */
#define HEAD_K_THETA        50.0f   /* 向きの比例ゲイン [mm/s / rad]（θ = 0.3 rad で速度差 15 mm/s） */
#define HEAD_DIFF_MAX       30.0f   /* 速度差の上限 [mm/s]（速度制御テストの上限 60 mm/s の半分） */
#define HEAD_THETA_MAX      0.5f    /* 位置を推定できないときの θ [rad]（約 29°） */
#define HEAD_INIT_Y_MM      CFG_FOLLOW_DIST_MM /* 位置推定の初期値 Y [mm]（追従距離） */
#define HEAD_LOOP_MS        10U     /* 制御周期 [ms] */
#define HEAD_US_PERIOD_MS   60U     /* 超音波を鳴らす間隔 [ms]（2個ずつの組を交互に） */
#define HEAD_LOST_MS        500U    /* どのセンサも検出できない状態がこれだけ続いたら、目標速度を 0 にする [ms]（テスト用。本番の見失い時間は CFG_LOST_TIME_MS） */
#define HEAD_PRINT_MS       50U     /* CSV を出す間隔 [ms] */

#endif /* CONFIG_H */
