/**
  ******************************************************************************
  * @file    motor_encoder_test.c
  * @brief   モータ + エンコーダ動作確認用テスト（Issue #18）
  *
  * 原本 Motor_Current_Measurement.c の Test 5 / Test 6 とその部品
  * （Motor*_Set, Encoder*_Get/Reset, Serial_*）を、ピン配置の変更だけで移植した。
  *
  * [ピン配置（原本 → 本プロジェクト）]
  *  Motor1 IN1/IN2 : PA6/PA7 (TIM3 CH1/CH2)  -> PA6/PA7 (TIM13_CH1 / TIM14_CH1, AF9)
  *  Motor2 IN1/IN2 : PA0/PA1 (TIM2)          -> PA1/PA0 (TIM2 CH2/CH1, CubeMX 生成の htim2。IN1=PA1, IN2=PA0)
  *  Encoder1 A/B   : PA8/PA9 (TIM1)          -> PA9/PA8 (TIM1 CH2=A相, CH1=B相, ラベル ENC1_A=PA9, ENC1_B=PA8, htim1)
  *  Encoder2 A/B   : PB6/PB7 (TIM4 CH1/CH2)  -> PB7/PB6 (TIM4 CH2=A相, CH1=B相, htim4)
  *  USART2         : PA2/PA3 (変更なし)
  *
  * 原本の LED(PB12-15)・スイッチ(PC10-13)・ADC(PC0-3) は液晶・超音波と競合するため移植していない。
  ******************************************************************************
  */
#include "motor_encoder_test.h"
#include "drive.h"
#include "follow_service.h"
#include "lcd.h"
#include "emergency_stop.h"
#include "ultrasonic.h"
#include "position_controller.h"
#include "speed_controller.h"
#include "config.h"
#include "state_manager.h"
#include "notify.h"
#include "follow_controller.h"
#include "heading_controller.h"
#include "target_estimator.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

extern TIM_HandleTypeDef htim1;     /* Encoder1（CubeMX 生成） */
extern TIM_HandleTypeDef htim2;     /* Motor2 PWM（CubeMX 生成） */
extern TIM_HandleTypeDef htim4;     /* Encoder2（CubeMX 生成） */
extern UART_HandleTypeDef huart2;   /* Serial（CubeMX 生成） */

extern TIM_HandleTypeDef htim13;    /* Motor1 IN1 (PA6)（CubeMX 生成） */
extern TIM_HandleTypeDef htim14;    /* Motor1 IN2 (PA7)（CubeMX 生成） */

/* ============================================================
   Constants（原本のまま）
   ============================================================ */
#define UART_TIMEOUT    100U        /* UART transmit timeout [ms] */
#define ESTOP_TEST_DUTY    20       /* Duty cycle for the emergency stop test [%] */
#define ENCODER_TEST_DUTY  50       /* Duty cycle for the 2-motor encoder test (menu 4) [%] */

/* 設定値（MM_PER_COUNT_*、POS_*、SPD_*、HEAD_*）は config.h に移した（#43） */
typedef struct { uint32_t tick; int32_t cnt; uint8_t duty; } SpdRaw;
static SpdRaw s_raw[SPD_RAW_NUM];   /* 速度制御中の生データ。停止後にまとめて出力する */

static char g_tx_buf[256];


/* ============================================================
   Function Prototypes
   ============================================================ */
static void MotorEncoderTest_Init(void);
static void Test_Motors_Encoders(void);
static void Test_PositionControl(void);
static void Test_SpeedControl(void);
static void Test_HeadingControl(void);
static void Test_HeadingResponse(void);
static void Test_StateManagement(void);
static void Test_FollowControl(void);
static void Test_Production(void);
static void Test_TargetDetect(void);
static void Test_Encoder_Monitor(void);
static void Test_Buzzer(void);
static void Test_Lcd(void);
static void Test_Ultrasonic(void);
static void Test_SwitchDetect(void);
static void Test_EmergencyStop(void);
static void Print_Menu(void);
static void Serial_Print(const char *str);
static void Serial_Println(const char *str);
static uint8_t Serial_ReceiveChar(char *c, uint32_t timeout_ms);
static uint8_t Serial_WaitEnter(void);
static uint8_t Serial_IsEnter(char c);
static uint8_t Serial_ReadNumber(uint32_t *value);

/* ============================================================
   Entry
   ============================================================ */
void MotorEncoderTest_Run(void)
{
    MotorEncoderTest_Init();
    Print_Menu();

    while (1)
    {
        char cmd = 0;
        if (Serial_ReceiveChar(&cmd, 200))
        {
            HAL_UART_Transmit(&huart2, (uint8_t *)&cmd, 1, UART_TIMEOUT);
            Serial_Println("");

            switch (cmd)
            {
                case '1': Test_SwitchDetect();      break;
                case '2': Test_EmergencyStop();     break;
                case '3': Test_Ultrasonic();        break;
                case '4': Test_Motors_Encoders();   break;
                case '5': Test_PositionControl();   break;
                case '6': Test_SpeedControl();      break;
                case '7': Test_Encoder_Monitor();   break;
                case '8': Test_Buzzer();            break;
                case '9': Test_Lcd();               break;
                case 'a':
                case 'A': Test_HeadingControl();    break;
                case 'b':
                case 'B': Test_StateManagement();   break;
                case 'c':
                case 'C': Test_FollowControl();     break;
                case 'd':
                case 'D': Test_Production();        break;
                case 'e':
                case 'E': Test_TargetDetect();      break;
                case 'f':
                case 'F': Test_HeadingResponse();   break;
                default:
                    Serial_Println("[!] Invalid input. Enter 1-9 or a-f.");
                    break;
            }
            Print_Menu();
        }
    }
}

static void MotorEncoderTest_Init(void)
{
    /* TODO(#18 レビュー指摘・見送り): Encoder1 (PA9/PA8) と Encoder2 (PB6/PB7) のプルアップは、
     *   CubeMX の .ioc に反映できなかった（生成コードが GPIO_NOPULL のまま）ため、ここで手書きで再設定している。
     *   この初期化を通らない本番コードではピンが浮く。.ioc で Pull-up にできたら、この再設定を削除すること。 */

    /* Encoder2 (PB6/PB7): CubeMX 生成の MspInit は NOPULL なので、プルアップに再設定する */
    GPIO_InitTypeDef enc2_gpio = {0};
    enc2_gpio.Pin       = ENC_2B_Pin | ENC_2A_Pin;
    enc2_gpio.Mode      = GPIO_MODE_AF_PP;
    enc2_gpio.Pull      = GPIO_PULLUP;
    enc2_gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    enc2_gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &enc2_gpio);

    /* Encoder1 (PA9/PA8): CubeMX の MspInit は NOPULL なので、プルアップに再設定する */
    GPIO_InitTypeDef enc1_gpio = {0};
    enc1_gpio.Pin       = ENC1_A_Pin | ENC1_B_Pin;
    enc1_gpio.Mode      = GPIO_MODE_AF_PP;
    enc1_gpio.Pull      = GPIO_PULLUP;
    enc1_gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    enc1_gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &enc1_gpio);

    /* Encoder1: TIM1, Encoder2: TIM4, Motor2: TIM2（いずれも CubeMX 生成） */
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);          /* Motor2 IN1 (PA1) */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);          /* Motor2 IN2 (PA0) */
    HAL_TIM_PWM_Start(&htim13, TIM_CHANNEL_1);         /* Motor1 IN1 (PA6) */
    HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);         /* Motor1 IN2 (PA7) */

    Motor1_Set(0);
    Motor2_Set(0);
}

/* ============================================================
   Menu
   ============================================================ */
static void Print_Menu(void)
{
    Serial_Println("\r\n================================================");
    Serial_Println("   Motor + Encoder test  (Issue #18)");
    Serial_Println("   STM32F446RE  Nucleo-64");
    Serial_Println("================================================");
    Serial_Println(" 1 : Switch ON/OFF detection (PB1, no motors)");
    Serial_Println(" 2 : Emergency stop (both motors run; press the stop button)");
    Serial_Println(" 3 : Ultrasonic (4 sensors, distance in mm)");
    Serial_Println(" 4 : Motor1 + Motor2 + Encoder1 + Encoder2 (all at once)");
    Serial_Println(" 5 : Position control (enter target distance, Motor1 + Motor2)");
    Serial_Println(" 6 : Speed control (enter target speed, Motor1 + Motor2)");
    Serial_Println(" 7 : Encoder monitor (no motor, rotate by hand)");
    Serial_Println(" 8 : Buzzer test (PB10)");
    Serial_Println(" 9 : LCD test (color fill, then STOP / FOLLOW / OBSTACLE / LOST / ESTOP)");
    Serial_Println(" a : Heading control (ultrasonic -> theta -> left/right speed, Motor1 + Motor2)");
    Serial_Println(" b : State management (ultrasonic + motor power switch -> LCD + buzzer, motors OFF)");
    Serial_Println(" c : Follow control (ultrasonic -> position P -> heading -> speed PI, Motor1 + Motor2, CSV log, no LCD)");
    Serial_Println(" d : Production run (same as c + LCD + buzzer, quiet log)");
    Serial_Println(" e : Target recognition at boot (shows detection while STOP, checks the startup spec, motors OFF)");
    Serial_Println(" f : Heading response (enter theta, check the cart really turns by that much, Motor1 + Motor2, no ultrasonic)");
    Serial_Println("------------------------------------------------");
    Serial_Print  (" Enter number > ");
}

/* ============================================================
   Test 7: Encoder monitor（モータは回さない。手で軸を回して確認する）
   ============================================================ */
static void Test_Encoder_Monitor(void)
{
    Serial_Println("\r\n[TEST 7] Encoder monitor (motors OFF)");
    Serial_Println("Rotate the shaft by hand. 'q' to stop, 'r' to reset counts.");

    Motor1_Set(0);
    Motor2_Set(0);
    Encoder1_Reset();
    Encoder2_Reset();

    while (1)
    {
        char c = 0;
        if (Serial_ReceiveChar(&c, 10))
        {
            if (c == 'q' || c == 'Q') break;
            if (c == 'r' || c == 'R') { Encoder1_Reset(); Encoder2_Reset(); }
        }

        /* 切り分け用: ピンの生のレベル（0/1）も表示する。軸を回して変化すれば配線・電源は生きている */
        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "\r  Enc1 cnt=%7ld (PA9 A=%d PA8 B=%d)   Enc2 cnt=%7ld (PB7 A=%d PB6 B=%d)   ",
                 (long)Encoder1_Get(),
                 (int)HAL_GPIO_ReadPin(ENC1_A_GPIO_Port, ENC1_A_Pin),
                 (int)HAL_GPIO_ReadPin(ENC1_B_GPIO_Port, ENC1_B_Pin),
                 (long)Encoder2_Get(),
                 (int)HAL_GPIO_ReadPin(ENC_2A_GPIO_Port, ENC_2A_Pin),
                 (int)HAL_GPIO_ReadPin(ENC_2B_GPIO_Port, ENC_2B_Pin));
        Serial_Print(g_tx_buf);

        HAL_Delay(50);
    }

    Serial_Println("\r\n[TEST 7] Done.");
}

/* ============================================================
   Test 8: Buzzer test（PB10 = BUZZER）
   PB10 を GPIO 出力で HIGH/LOW する（アクティブブザー想定。ブザーは 2SC1815L-Y 経由で駆動）。
   ============================================================ */
static void Test_Buzzer(void)
{
    Serial_Println("\r\n[TEST 8] Buzzer test (PB10)");
    Serial_Println("Press Enter to start, 'q' to cancel...");

    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    /* 短く3回: 200ms ON / 200ms OFF */
    Serial_Println("  Short beep x3");
    for (int i = 0; i < 3; i++)
    {
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        HAL_Delay(200);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        HAL_Delay(200);
    }
    HAL_Delay(500);

    /* 長く1回: 1000ms ON */
    Serial_Println("  Long beep x1");
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
    HAL_Delay(1000);
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);

    Serial_Println("[TEST 8] Done. Check that the buzzer sounded 3 short + 1 long.");
}

/* ============================================================
   Test 1: スイッチ（モータ電源の緊急停止ボタン）の ON/OFF の検出テスト（モータは動かさない）
   PB1（ESTOP_SENSE）がモータ 12V の分圧を読む（HIGH = 電源 ON、LOW = OFF）。ボタンを押している間だけ OFF になる。
   生のレベル（raw）と、100ms の間に HIGH だった割合、確定後の状態（EmergencyStop の判定）、ON/OFF の変化の回数を表示する。
   確定の条件: raw が 5 回連続で LOW なら OFF（約 50ms）、2 回連続で HIGH なら ON（約 20ms）。
   ============================================================ */
static void Test_SwitchDetect(void)
{
    Serial_Println("\r\n[TEST 1] Switch ON/OFF detection (PB1: HIGH = motor power ON, LOW = OFF)");
    Serial_Println("Press and release the emergency stop button. Motors stay OFF. 'q' to stop, 'r' to reset the counts.");
    Serial_Println("raw: PB1 level.  high: share of HIGH in the last 100 ms (1 ms sampling).  state: confirmed by EmergencyStop.");

    Motor1_Set(0);      /* 念のためモータは止めておく */
    Motor2_Set(0);

    uint8_t  prev     = EmergencyStop_PowerOn();
    uint32_t n_on     = 0U;                 /* OFF → ON と確定した回数 */
    uint32_t n_off    = 0U;                 /* ON → OFF と確定した回数 */
    uint32_t t_edge   = HAL_GetTick();      /* 状態が変わった時刻 */
    uint32_t t_print  = HAL_GetTick();
    uint32_t samples  = 0U;
    uint32_t highs    = 0U;

    snprintf(g_tx_buf, sizeof(g_tx_buf), "  initial state: %s\r\n", prev ? "ON" : "OFF");
    Serial_Print(g_tx_buf);

    while (1)
    {
        char c = 0;
        if (Serial_ReceiveChar(&c, 1))          /* 受信待ち 1ms を、読み取り間隔の待ちとして使う */
        {
            if (c == 'q' || c == 'Q') break;
            if (c == 'r' || c == 'R') { n_on = 0U; n_off = 0U; }
        }

        samples++;
        if (HAL_GPIO_ReadPin(ESTOP_SENSE_GPIO_Port, ESTOP_SENSE_Pin) == GPIO_PIN_SET) highs++;

        uint8_t now = EmergencyStop_PowerOn();
        if (now != prev)
        {
            uint32_t t = HAL_GetTick();
            if (now) n_on++; else n_off++;
            snprintf(g_tx_buf, sizeof(g_tx_buf), "\r  %s (after %lu ms in the previous state)                    \r\n",
                     now ? ">>> ON  (button released)" : "<<< OFF (button pressed)", (unsigned long)(t - t_edge));
            Serial_Print(g_tx_buf);
            t_edge = t;
            prev   = now;
        }

        if (HAL_GetTick() - t_print >= 100U)
        {
            t_print = HAL_GetTick();
            snprintf(g_tx_buf, sizeof(g_tx_buf), "\r  raw = %d   high = %3lu%%   state = %-3s   ON count = %lu   OFF count = %lu   ",
                     (int)HAL_GPIO_ReadPin(ESTOP_SENSE_GPIO_Port, ESTOP_SENSE_Pin),
                     (unsigned long)(samples ? (highs * 100U / samples) : 0U),
                     now ? "ON" : "OFF", (unsigned long)n_on, (unsigned long)n_off);
            Serial_Print(g_tx_buf);
            samples = 0U;
            highs   = 0U;
        }
    }

    snprintf(g_tx_buf, sizeof(g_tx_buf), "\r\n  ON count = %lu, OFF count = %lu\r\n", (unsigned long)n_on, (unsigned long)n_off);
    Serial_Print(g_tx_buf);
    Serial_Println("[TEST 1] Done. Check: button not pressed -> ON (high near 100%); pressed -> OFF (high near 0%).");
}

/* ============================================================
   Test 2: 緊急停止のテスト（Motor1 と Motor2 を同時に回して、緊急停止ボタンで止める）
   緊急停止ボタン = モータ電源の押しボタン（ノーマルクローズ形・自己保持しない）。押している間だけ 12V が切れ、離すと戻る。
   PB1（ESTOP_SENSE）がモータ 12V の分圧を読む（HIGH = 電源 ON、LOW = OFF）。
   ボタンを押すと 12V が切れてモータが止まる。同時に EmergencyStop（SysTick の 10ms 周期の読み取り）が
   PWM の出力を 0 にしてラッチするので、ボタンを離して 12V が戻ってもモータは勝手に回らない。'r' で解除して再開する。
   このテストの間だけ緊急停止を有効にする（テスト 4/5/6 には組み込まない）。
   ============================================================ */
static void Test_EmergencyStop(void)
{
    Serial_Println("\r\n[TEST 2] Emergency stop (push button cuts the motor 12V; sensed on PB1: HIGH = power ON, LOW = OFF)");
    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "Motor1 and Motor2 ramp up to %d%% duty and keep running. Press the emergency stop button to stop.\r\n",
             ESTOP_TEST_DUTY);
    Serial_Print(g_tx_buf);
    Serial_Println("After the stop, releasing the button (12V returns) must NOT restart the motors. 'r' = clear and restart, 'q' = quit.");
    Serial_Println("Do not press the button (motor power ON). Press Enter to start, 'q' to cancel...");

    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    Motor1_Set(0);
    Motor2_Set(0);
    EmergencyStop_Clear();
    EmergencyStop_Enable(1U);       /* このテストの間だけ、緊急停止（モータ出力の 0 化とラッチ）を有効にする */

    uint8_t  prev    = EmergencyStop_PowerOn();
    uint32_t t_print = HAL_GetTick();
    uint32_t t_step  = HAL_GetTick();
    int      d       = 0;               /* 今のデューティ[%] */

    while (1)
    {
        char c = 0;
        if (Serial_ReceiveChar(&c, 5))
        {
            if (c == 'q' || c == 'Q') break;
            if (c == 'r' || c == 'R')
            {
                if (EmergencyStop_PowerOn())
                {
                    EmergencyStop_Clear();
                    d = 0;
                    t_step = HAL_GetTick();
                    Serial_Print("\r  latch cleared. restarting\r\n");
                }
                else
                {
                    Serial_Print("\r  release the emergency stop button first\r\n");
                }
            }
        }

        uint8_t now = EmergencyStop_PowerOn();
        if (now != prev)
        {
            prev = now;
            snprintf(g_tx_buf, sizeof(g_tx_buf), "\r  %s                                              \r\n",
                     now ? ">>> button released (motor power ON)" : "<<< button pressed (motor power OFF = emergency stop)");
            Serial_Print(g_tx_buf);
        }

        /* モータの駆動: 電源 ON で、ラッチされていないときだけ、300ms ごとに 5% ずつ ESTOP_TEST_DUTY まで上げる */
        if (now && !EmergencyStop_IsActive())
        {
            if (d < ESTOP_TEST_DUTY && HAL_GetTick() - t_step >= 300U)
            {
                t_step = HAL_GetTick();
                d += 5;
            }
            Motor1_Set((int16_t)d);
            Motor2_Set((int16_t)d);
        }

        if (HAL_GetTick() - t_print >= 100U)
        {
            t_print = HAL_GetTick();
            snprintf(g_tx_buf, sizeof(g_tx_buf),
                     "\r  raw = %d  power = %-3s  motors = %-8s  duty = %2d%%  OFF count = %lu  latched = %d   ",
                     (int)HAL_GPIO_ReadPin(ESTOP_SENSE_GPIO_Port, ESTOP_SENSE_Pin), now ? "ON" : "OFF",
                     EmergencyStop_IsActive() ? "STOPPED" : (now && d > 0 ? "RUNNING" : "IDLE"),
                     EmergencyStop_IsActive() ? 0 : d,
                     (unsigned long)EmergencyStop_OffCount(), (int)EmergencyStop_IsActive());
            Serial_Print(g_tx_buf);
        }
    }

    Motor1_Set(0);
    Motor2_Set(0);
    EmergencyStop_Enable(0U);       /* 無効に戻し、ラッチも解除する（4/5/6 のテストには影響させない） */
    EmergencyStop_Clear();

    snprintf(g_tx_buf, sizeof(g_tx_buf), "\r\n  OFF count = %lu\r\n", (unsigned long)EmergencyStop_OffCount());
    Serial_Print(g_tx_buf);
    Serial_Println("[TEST 2] Done. Check: button pressed -> motors stop, STOPPED and latched = 1; released -> motors stay stopped until 'r'.");
}

/* ============================================================
   Test 3: 超音波（本処理）。接続確認のあと、距離[mm]を 60ms ごとに表示する。'q' で終了
   ============================================================ */
static void Test_Ultrasonic(void)
{
    Serial_Println("\r\n[TEST 3] Ultrasonic. 'q' to stop.");

    Ultrasonic_Init();      /* TIM5 を 1us のストップウォッチとして動かす（何度呼んでも問題ない） */

    uint8_t ok_mask = 0U;
    int check = Ultrasonic_CheckConnection(&ok_mask);
    for (int i = 0; i < US_SENSOR_NUM; i++)
    {
        snprintf(g_tx_buf, sizeof(g_tx_buf), "sensor%d: %s\r\n", i,
                 (ok_mask & (1U << i)) ? "OK" : "NG (no response)");
        Serial_Print(g_tx_buf);
    }
    snprintf(g_tx_buf, sizeof(g_tx_buf), "result=%d ok_mask=0x%02X\r\n", check, ok_mask);
    Serial_Print(g_tx_buf);

    int pair_id = 0;
    while (1)
    {
        char c = 0;
        if (Serial_ReceiveChar(&c, 10) && (c == 'q' || c == 'Q')) break;

        /* 60ms ごとに組を交互に鳴らす（受信待ち 10ms + 待ち 50ms） */
        Ultrasonic_Trigger(pair_id);
        pair_id = (pair_id + 1) % US_PAIR_NUM;
        HAL_Delay(50);

        float dist[US_SENSOR_NUM];
        int   no_resp[US_SENSOR_NUM];
        Ultrasonic_GetResult(dist, no_resp);

        Serial_Print("\r");
        for (int i = 0; i < US_SENSOR_NUM; i++)
        {
            if (no_resp[i]) snprintf(g_tx_buf, sizeof(g_tx_buf), "   -  ");
            else            snprintf(g_tx_buf, sizeof(g_tx_buf), "%4d  ", (int)dist[i]);
            Serial_Print(g_tx_buf);
        }
    }

    Serial_Println("\r\n[TEST 3] Done.");
}

/* ============================================================
   Test 9: LCD test（MSP2807。CS=PB12, RESET=PA10, DC/RS=PB14, SCK=PB13, SDI=PB15）
   単色(赤→緑→青)のあと、状態表示(停止中 → 追従中 → 障害物停止 → 見失い → 緊急停止)を順に表示する。
   ============================================================ */
static void Test_Lcd(void)
{
    Serial_Println("\r\n[TEST 9] LCD test (MSP2807, ILI9341 assumed)");
    Serial_Println("Press Enter to start, 'q' to cancel...");
    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    Lcd_Init();

    /* 単色 赤→緑→青 を順に表示（表示されるか、色が合っているかの確認） */
    Serial_Println("  Fill: red -> green -> blue");
    Lcd_FillScreen(LCD_RGB(255, 0, 0));
    HAL_Delay(600);
    Lcd_FillScreen(LCD_RGB(0, 255, 0));
    HAL_Delay(600);
    Lcd_FillScreen(LCD_RGB(0, 0, 255));
    HAL_Delay(600);

    /* 状態表示: 停止中 → 追従中 → 障害物停止 → 見失い → 緊急停止（各2秒） */
    Serial_Println("  State: STOP (yellow / square)");
    Lcd_DrawState(LCD_STATE_STOP);
    HAL_Delay(2000);
    Serial_Println("  State: FOLLOW (green / triangle)");
    Lcd_DrawState(LCD_STATE_FOLLOW);
    HAL_Delay(2000);
    Serial_Println("  State: FOLLOW + OBSTACLE stop (green / triangle + wall + OBSTACLE)");
    Lcd_DrawState(LCD_STATE_FOLLOW_OBSTACLE);
    HAL_Delay(2000);
    Serial_Println("  State: LOST (yellow / warning)");
    Lcd_DrawState(LCD_STATE_LOST);
    HAL_Delay(2000);
    Serial_Println("  State: ESTOP (yellow / warning)");
    Lcd_DrawState(LCD_STATE_ESTOP);

    Serial_Println("[TEST 9] Done. Check: R,G,B fills, then STOP(yellow), FOLLOW(green), FOLLOW+OBSTACLE(green, wall, OBSTACLE), LOST(yellow), ESTOP(yellow). Last one stays.");
}

/* ============================================================
   Test b: 状態管理テスト（Issue #37）。モータは動かさない。
   超音波 4 個とモータ電源の入切から State_Update() で状態を決め、液晶とブザーを連動させる。
   モータ電源（緊急停止ボタンのスイッチ）の OFF→ON で追従中になる。
   ============================================================ */
static void Test_StateManagement(void)
{
    Serial_Println("\r\n[TEST b] State management + LCD + buzzer (motors OFF)");
    Serial_Println("  Start: STOP (yellow, buzzer 1s/1s). Motor power OFF->ON -> FOLLOW (green, buzzer off).");
    Serial_Println("  FOLLOW: nothing within 300mm for 1 s -> STOP(LOST). Power OFF -> STOP(EMERGENCY).");
    Serial_Println("  FOLLOW: inner sensor (d1/d2) <= 40mm -> FOLLOW+OBSTACLE (buzzer 2s/2s), resumes above 50mm.");
    Serial_Println("  Restart after LOST/EMERGENCY: power OFF->ON. Starting with the power already ON does not start.");
    Serial_Println("Press Enter to start, 'q' to stop...");

    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    Motor1_Set(0);
    Motor2_Set(0);
    Lcd_Init();
    Ultrasonic_Init();
    Notify_Init();
    EmergencyStop_Clear();
    EmergencyStop_Enable(1U);           /* モータ電源 OFF でモータを止める（このテストではモータは回さない） */

    uint32_t now = HAL_GetTick();
    State_Init(EmergencyStop_PowerOn(), now);

    StateIn  in;
    StateOut out;
    memset(&in,  0, sizeof(in));
    memset(&out, 0, sizeof(out));
    out.display_mode = DISP_STOP;

    State    prev_state = STATE_STOP;
    int      last_mode  = -1;           /* 前回表示した表示モード（-1: まだ表示していない） */
    int      pair_id    = 0;
    uint8_t  stopped    = 0U;
    uint32_t t_state    = now;
    uint32_t t_disp     = now;
    uint32_t t_us       = now;

    while (1)
    {
        t_state += CFG_STATE_LOOP_MS;
        if ((int32_t)(HAL_GetTick() - t_state) > (int32_t)(CFG_STATE_LOOP_MS * 20U))
        {
            t_state = HAL_GetTick();    /* 液晶の描画（約 0.12 秒）で遅れたときは、遅れを取り戻さず今に合わせる */
        }
        while ((int32_t)(HAL_GetTick() - t_state) < 0)
        {
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
            {
                char key = (char)(huart2.Instance->DR & 0xFFU);
                if (key == 'q' || key == 'Q') stopped = 1U;
            }
        }
        if (stopped) break;

        now = HAL_GetTick();

        /* 超音波：60ms ごとに組を交互に鳴らす */
        if ((int32_t)(now - t_us) >= 0)
        {
            Ultrasonic_Trigger(pair_id);
            pair_id = (pair_id + 1) % US_PAIR_NUM;
            t_us += HEAD_US_PERIOD_MS;
        }

        /* 状態管理（10ms） */
        in.power_on = EmergencyStop_PowerOn();
        in.now_ms   = now;
        Ultrasonic_GetResult(in.dist_mm, in.no_resp);
        State_Update(&in, &out);

        if (prev_state == STATE_STOP && out.state == STATE_FOLLOW)
        {
            EmergencyStop_Clear();      /* 追従を開始するとき、緊急停止のラッチを解除する */
        }
        prev_state = out.state;

        Notify_Buzzer(out.display_mode, now);

        /* 表示モードが変わったら、理由が分かるように 1 行出す */
        if ((int)out.display_mode != last_mode)
        {
            last_mode = (int)out.display_mode;
            snprintf(g_tx_buf, sizeof(g_tx_buf),
                     "  t=%lu ms  %-16s  power=%d  d=[%d,%d,%d,%d]\r\n",
                     (unsigned long)now, State_DisplayModeName(out.display_mode), (int)in.power_on,
                     in.no_resp[0] ? -1 : (int)in.dist_mm[0], in.no_resp[1] ? -1 : (int)in.dist_mm[1],
                     in.no_resp[2] ? -1 : (int)in.dist_mm[2], in.no_resp[3] ? -1 : (int)in.dist_mm[3]);
            Serial_Print(g_tx_buf);
        }

        /* 液晶（100ms ごとに確認。描くのは表示モードが変わったときだけ） */
        if ((int32_t)(now - t_disp) >= 0)
        {
            t_disp = now + CFG_DISPLAY_LOOP_MS;
            Notify_Display(out.display_mode);
        }
    }

    Notify_BuzzerOff();
    EmergencyStop_Enable(0U);
    EmergencyStop_Clear();
    Serial_Println("[TEST b] Done.");
}

/* 'q' が来ていたら 1 を返す。受信済みの 1 文字を読む。
 * SR を読んでから DR を読むので、受信オーバーラン（ORE）が起きていてもフラグが消え、次の受信を読める */
static uint8_t Serial_QuitPressed(void)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) || __HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
    {
        char key = (char)(huart2.Instance->DR & 0xFFU);
        return (key == 'q' || key == 'Q') ? 1U : 0U;
    }
    return 0U;
}

/* ============================================================
   追従の実行ループ（メニュー c と d で共通）。追従の中身は follow_service.c。
   ここは、周期の時刻待ち、'q' での中断、シリアルへの出力だけを受け持つ。
   lcd=1 のときは、表示モードが変わった周期に液晶を描く（約 0.12 秒、制御が止まる。止める前にモータは 0 にしてある）。
   csv=1 のときは、毎周期の値を CSV で出す（調整用）。csv=0 のときは、表示モードが変わったときの 1 行だけ。
   ============================================================ */
static void Follow_RunLoop(uint8_t drive, uint8_t lcd, uint8_t csv)
{
    uint8_t ok_mask = 0U;
    int check = FollowService_Init(drive, lcd, &ok_mask);
    snprintf(g_tx_buf, sizeof(g_tx_buf), "# ultrasonic check: result=%d ok_mask=0x%02X\r\n", check, ok_mask);
    Serial_Print(g_tx_buf);
    if (drive && check != 0)
    {
        Serial_Println("# [!] Some sensors do not respond. Aborted (motors were not started).");
        FollowService_Stop();
        return;
    }

    Serial_Println(drive ? "# DRIVE mode. Waiting for the motor power OFF->ON to start."
                         : "# MONITOR mode (motors off).");
    if (csv)
    {
        Serial_Println("# t_ms,mode,d0,d1,d2,d3,est,Y_mm,theta_x10deg,vlim,v_ref,L_ref,R_ref,L_mmps,R_mmps,L_duty,R_duty  (mode: 0 STOP 1 FOLLOW 2 OBSTACLE 3 LOST 4 ESTOP)");
    }

    uint32_t t_start = HAL_GetTick();
    uint32_t t_next  = t_start;
    uint32_t t_print = t_start;
    uint8_t  stopped = 0U;
    int      last_mode = -1;

    while (1)
    {
        t_next += CFG_STATE_LOOP_MS;
        while ((int32_t)(HAL_GetTick() - t_next) < 0)
        {
            if (Serial_QuitPressed()) stopped = 1U;
        }
        if (Serial_QuitPressed()) stopped = 1U;     /* 周期が遅れて待ちに入らなかったときも、毎周期かならず 1 回は確認する */
        if (stopped) break;

        uint32_t now = HAL_GetTick();
        if (FollowService_Step(now)) t_next = HAL_GetTick();   /* 液晶を描いて止まっていた。遅れを取り戻して連続で回さない */

        const FollowSnapshot *f = FollowService_Snapshot();
        if ((int)f->mode != last_mode)
        {
            last_mode = (int)f->mode;
            snprintf(g_tx_buf, sizeof(g_tx_buf), "# t=%lu ms  %s\r\n", (unsigned long)(now - t_start), State_DisplayModeName(f->mode));
            Serial_Print(g_tx_buf);
        }

        if (csv && (now - t_print >= HEAD_PRINT_MS))
        {
            t_print = now;
            snprintf(g_tx_buf, sizeof(g_tx_buf),
                     "%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                     (unsigned long)(now - t_start), (int)f->mode,
                     (int)f->dist_mm[0], (int)f->dist_mm[1], (int)f->dist_mm[2], (int)f->dist_mm[3],
                     f->estimated, (int)f->y_mm,
                     (int)(f->theta_rad * (180.0f / 3.14159265f) * 10.0f),
                     (int)f->v_lim, (int)f->v_ref, (int)f->ref[0], (int)f->ref[1], (int)f->speed[0], (int)f->speed[1],
                     (int)(f->duty[0] + 0.5f), (int)(f->duty[1] + 0.5f));
            Serial_Print(g_tx_buf);
        }
    }

    FollowService_Stop();
    Serial_Println("# Stopped by user ('q').");
}

/* ============================================================
   Test c: 追従制御の調整用（Issue #48）。モータが回る。液晶は出さない（制御の周期を乱さないため）。
   超音波 4 個 → 位置推定 → 位置P（追従距離を保つ目標速度 v*）→ 向き制御（左右に分ける）
   → 加速制限 → 左右それぞれの速度PI → モータ。状態管理（Test b と同じ）に従って動作・停止する。
   開始はモータ電源の OFF→ON。モータ電源 OFF、見失い、障害物、'q' で止まる。毎周期の値を CSV で出す。
   ============================================================ */
static void Test_FollowControl(void)
{
    Serial_Println("\r\n[TEST c] Follow control (ultrasonic x4, Motor1 + Motor2, Encoder1 + Encoder2)");
    Serial_Println("!! The motors run. Lift the wheels off the ground for the first run. 'q' or motor power OFF stops.");
    Serial_Println("Start: the motor power switch OFF->ON (starting with the power already ON does not start).");
    Serial_Println("Put the target (board) 100-300mm in front: the cart keeps about 100mm. Nothing for 1 s -> STOP(LOST).");
    Serial_Println("Enter = drive the motors / 'm' = monitor only (motors off) / 'q' = cancel.");

    uint8_t drive = 0U;
    while (1)
    {
        char c = 0;
        if (!Serial_ReceiveChar(&c, HAL_MAX_DELAY)) continue;
        if (c == 'q' || c == 'Q') { Serial_Println("Cancelled."); return; }
        if (c == 'm' || c == 'M') { drive = 0U; break; }
        if (Serial_IsEnter(c))    { drive = 1U; break; }
    }

    Follow_RunLoop(drive, 0U, 1U);
    Serial_Println("[TEST c] Done.");
}

/* ============================================================
   Run d: 本番実行（Issue #48）。メニュー c と同じ追従に、液晶とブザーの連動をつけたもの。
   液晶は表示モードが変わったときだけ描く。描くとき（約 0.12 秒）は、先にモータを止めて制御の状態を捨てる。
   ログは、表示モードが変わったときの 1 行だけ。'q' で止まる。
   ============================================================ */
static void Test_Production(void)
{
    Serial_Println("\r\n[RUN d] Production run (follow + LCD + buzzer)");
    Serial_Println("!! The motors run. 'q' or motor power OFF stops.");
    Serial_Println("Start: the motor power switch OFF->ON. Put the target (board) in front: the cart keeps about 100mm.");
    Serial_Println("LCD is redrawn when the mode changes; the motors are stopped while it draws (about 0.12 s).");
    Serial_Println("Press Enter to start, 'q' to cancel...");

    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    Follow_RunLoop(1U, 1U, 0U);
    Serial_Println("[RUN d] Done.");
}

/* 1 行表示（\r で同じ行を書き換えている）を消す。履歴として残す行を出す前に呼ぶ */
static void StatusLine_Clear(void)
{
    Serial_Print("\r                                                                                                              \r");
}

/* ============================================================
   Test e: 追従対象の認識（起動直後の仕様の確認）。モータは回さない。液晶・ブザーも使わない。
   起動直後の仕様（INP-01、US-03、R42）:
     1. 起動直後は「停止中」。要因なし（STOP）。モータ電源がすでに ON でも、開始しない。
     2. 対象は、4個のどれかが 300mm 以内（有効範囲 20〜4000mm）を検出したら「検出あり」。
        停止中でも検出は更新される（開始する前に、対象を認識できているか確かめられる）。
     3. 開始は、モータ電源の OFF→ON。開始すると「追従中」になる（このテストではモータは回らない）。
     4. 追従中に 1 秒間、対象を検出できないと「停止中（見失い）」になる。
   ここでは、距離・検出あり/なし・推定位置を表示し、1〜4 が仕様どおりに起きたら [OK] を出す。
   ============================================================ */
static void Test_TargetDetect(void)
{
    Serial_Println("\r\n[TEST e] Target recognition at boot (motors OFF, no LCD, no buzzer)");
    Serial_Println("  Spec: boot = STOP. Power already ON at boot does NOT start. Target = any sensor <= 300mm.");
    Serial_Println("  Detection is shown even while STOP. Start = motor power OFF->ON. FOLLOW + 1 s without target -> LOST.");
    Serial_Println("  One status line (rewritten every 200 ms): POWER / STATE / TARGET / OBSTACLE, then the 4 distances and X,Y.");
    Serial_Println("    TARGET YES = any sensor <= 300mm.  OBSTACLE YES = inner sensor d1/d2 <= 40mm.  '*' after a distance = within 300mm.");
    Serial_Println("  Try: (1) boot with the target in front (2) move the target away/in (3) power OFF->ON (4) remove the target for 1 s.");
    Serial_Println("Press Enter to start, 'q' to stop...");

    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    Motor1_Set(0);
    Motor2_Set(0);
    Ultrasonic_Init();
    uint8_t ok_mask = 0U;
    int check = Ultrasonic_CheckConnection(&ok_mask);
    snprintf(g_tx_buf, sizeof(g_tx_buf), "# ultrasonic check: result=%d ok_mask=0x%02X\r\n", check, ok_mask);
    Serial_Print(g_tx_buf);

    EmergencyStop_Clear();
    EmergencyStop_Enable(1U);           /* モータ電源 OFF で出力を止める（このテストではモータは回さない） */
    TargetEst_Reset(HEAD_INIT_Y_MM);

    uint32_t now = HAL_GetTick();
    uint8_t  power0 = EmergencyStop_PowerOn();
    State_Init(power0, now);

    UsResult us;
    memset(&us, 0, sizeof(us));
    for (int i = 0; i < US_SENSOR_NUM; i++) us.dist_mm[i] = -1.0f;
    StateIn  in;
    StateOut out;
    memset(&in,  0, sizeof(in));
    memset(&out, 0, sizeof(out));

    snprintf(g_tx_buf, sizeof(g_tx_buf), "# boot: motor power is %s\r\n", power0 ? "ON (must NOT start)" : "OFF");
    Serial_Print(g_tx_buf);
    Serial_Println("# Events are kept as lines with [OK]/[NG]. The status line below them updates in place.");

    uint32_t t_start = now;
    uint32_t t_next  = now;
    uint32_t t_us    = now;
    uint32_t t_print = now;
    int      pair_id = 0;
    uint8_t  stopped = 0U;
    uint8_t  first   = 1U;
    uint8_t  prev_power  = power0;
    int      prev_detect = -1;
    int      prev_jump   = -1;
    int      prev_mode   = -1;
    uint8_t  saw_start   = 0U;

    while (1)
    {
        t_next += CFG_STATE_LOOP_MS;
        while ((int32_t)(HAL_GetTick() - t_next) < 0)
        {
            if (Serial_QuitPressed()) stopped = 1U;
        }
        if (Serial_QuitPressed()) stopped = 1U;
        if (stopped) break;

        now = HAL_GetTick();
        if ((int32_t)(now - t_us) >= 0)
        {
            Ultrasonic_Trigger(pair_id);
            pair_id = (pair_id + 1) % US_PAIR_NUM;
            t_us += HEAD_US_PERIOD_MS;
        }

        float dist[US_SENSOR_NUM];
        int   no_resp[US_SENSOR_NUM];
        Ultrasonic_GetResult(dist, no_resp);
        (void)TargetEst_Update(dist, no_resp, &us);

        in.power_on = EmergencyStop_PowerOn();
        in.now_ms   = now;
        in.est_valid = (uint8_t)(us.estimated ? 1U : 0U);
        in.x_mm      = us.x_mm;
        in.y_mm      = us.y_mm;
        for (int i = 0; i < US_SENSOR_NUM; i++) { in.dist_mm[i] = dist[i]; in.no_resp[i] = no_resp[i]; }
        State_Update(&in, &out);

        uint32_t t = now - t_start;

        /* 起動直後の最初の判定：停止中のままであること（電源がすでに ON でも開始しない） */
        if (first)
        {
            first = 0U;
            StatusLine_Clear();
            snprintf(g_tx_buf, sizeof(g_tx_buf), "# [%s] right after boot: state = %s (expected STOP)\r\n",
                     (out.state == STATE_STOP && out.stop_cause == CAUSE_NONE) ? "OK" : "NG",
                     State_DisplayModeName(out.display_mode));
            Serial_Print(g_tx_buf);
        }

        /* 検出あり/なしが変わったとき */
        if ((int)out.target_detected != prev_detect)
        {
            prev_detect = (int)out.target_detected;
            StatusLine_Clear();
            snprintf(g_tx_buf, sizeof(g_tx_buf), "# t=%lu ms  target %s  (state = %s)\r\n", (unsigned long)t,
                     out.target_detected ? "DETECTED (<= 300mm)" : "NOT detected",
                     State_DisplayModeName(out.display_mode));
            Serial_Print(g_tx_buf);
        }

        /* 位置の急変を検出したとき（CFG_LOST_JUMP_ENABLE=0 のときも、確認のために出す） */
        if ((int)out.position_jump != prev_jump)
        {
            if (prev_jump >= 0 && out.position_jump)
            {
                StatusLine_Clear();
                snprintf(g_tx_buf, sizeof(g_tx_buf), "# t=%lu ms  position JUMP (> %d mm in %u ms)%s\r\n", (unsigned long)t,
                         (int)CFG_LOST_JUMP_MM, (unsigned)CFG_LOST_JUMP_WINDOW_MS,
                         CFG_LOST_JUMP_ENABLE ? (out.state == STATE_STOP && out.stop_cause == CAUSE_LOST ? "  -> LOST" : "") : "  (jump rule is disabled: shown only)");
                Serial_Print(g_tx_buf);
            }
            prev_jump = (int)out.position_jump;
        }

        /* モータ電源が変わったとき */
        if (in.power_on != prev_power)
        {
            StatusLine_Clear();
            snprintf(g_tx_buf, sizeof(g_tx_buf), "# t=%lu ms  motor power %s\r\n", (unsigned long)t, in.power_on ? "OFF->ON" : "ON->OFF");
            Serial_Print(g_tx_buf);
            prev_power = in.power_on;
        }

        /* 表示モード（状態）が変わったとき：仕様どおりかを判定する */
        if ((int)out.display_mode != prev_mode)
        {
            if (prev_mode >= 0)
            {
                StatusLine_Clear();
                snprintf(g_tx_buf, sizeof(g_tx_buf), "# t=%lu ms  %s -> %s", (unsigned long)t,
                         State_DisplayModeName((DisplayMode)prev_mode), State_DisplayModeName(out.display_mode));
                Serial_Print(g_tx_buf);
                if (out.display_mode == DISP_FOLLOW)
                {
                    saw_start = 1U;
                    Serial_Println(out.target_detected ? "   [OK] started by power OFF->ON, target recognized"
                                                       : "   [OK] started by power OFF->ON (no target yet: LOST in 1 s)");
                }
                else if (out.display_mode == DISP_LOST)
                {
                    Serial_Println(saw_start ? "   [OK] no target for 1 s while FOLLOW -> LOST"
                                             : "   [NG] LOST without a start");
                }
                else
                {
                    Serial_Println("");
                }
            }
            prev_mode = (int)out.display_mode;
        }

        if (now - t_print >= HEAD_PRINT_MS * 4U)       /* 200ms ごとに、同じ行を書き換える */
        {
            t_print = now;
            char d[4][8];
            for (int i = 0; i < US_SENSOR_NUM; i++)
            {
                if (no_resp[i])                                                  snprintf(d[i], sizeof(d[i]), "  --");
                else if (dist[i] <= CFG_DETECT_MAX_MM && dist[i] >= US_RANGE_MIN_MM) snprintf(d[i], sizeof(d[i]), "%4d*", (int)dist[i]);
                else                                                             snprintf(d[i], sizeof(d[i]), "%4d ", (int)dist[i]);
            }
            snprintf(g_tx_buf, sizeof(g_tx_buf),
                     "\rPOWER %-3s | STATE %-6s | TARGET %-3s | OBSTACLE %-3s | JUMP %-3s | d0%s d1%s d2%s d3%s | X%5d Y%5d   ",
                     in.power_on ? "ON" : "OFF",
                     out.state == STATE_FOLLOW ? "FOLLOW" : "STOP",
                     out.target_detected ? "YES" : "no",
                     out.obstacle_detected ? "YES" : "no",
                     out.position_jump ? "YES" : "no",
                     d[0], d[1], d[2], d[3],
                     us.estimated ? (int)us.x_mm : 0, us.estimated ? (int)us.y_mm : 0);
            Serial_Print(g_tx_buf);
        }
    }

    Motor1_Set(0);
    Motor2_Set(0);
    EmergencyStop_Enable(0U);
    EmergencyStop_Clear();
    StatusLine_Clear();
    Serial_Println("# Stopped by user ('q').");
    Serial_Println("[TEST e] Done.");
}

/* ============================================================
   Test 4: モータ 2 個とエンコーダ 2 個を同時に動かす
   Motor1 と Motor2 を同じデューティで同時にランプアップして保持し、Encoder1/Encoder2 の値を同時に表示する。
   ============================================================ */
static void Test_Motors_Encoders(void)
{
    Serial_Println("\r\n[TEST 4] Motor1 + Motor2 + Encoder1 + Encoder2 (simultaneous)");
    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "Motor1 and Motor2 ramp 0->%d%% duty together, then hold. Both encoder counts are displayed.\r\n",
             ENCODER_TEST_DUTY);
    Serial_Print(g_tx_buf);
    Serial_Println("Press Enter to start, 'q' to stop...");

    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    Encoder1_Reset();
    Encoder2_Reset();

    /* 300ms(=50ms x 6) ごとに 5% ずつ上げ、ENCODER_TEST_DUTY% に達したら保持する。毎周回 'q' を確認する */
    Serial_Println("  Ramp up in steps of 5% -- press 'q' to stop");

    int32_t prev1 = Encoder1_Get();
    int32_t prev2 = Encoder2_Get();
    int d = 0;
    char c = 0;

    Motor1_Set(0);
    Motor2_Set(0);
    for (int tick = 0; ; tick++)
    {
        if (Serial_ReceiveChar(&c, 10))
        {
            if (c == 'q' || c == 'Q') break;
        }

        if (tick % 6 == 0 && d <= ENCODER_TEST_DUTY)
        {
            Motor1_Set((int16_t)d);
            Motor2_Set((int16_t)d);
            d += 5;
        }

        int32_t count1 = Encoder1_Get();
        int32_t count2 = Encoder2_Get();
        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "\r  Enc1 = %7ld (d=%+5ld)   Enc2 = %7ld (d=%+5ld)   ",
                 (long)count1, (long)(count1 - prev1), (long)count2, (long)(count2 - prev2));
        Serial_Print(g_tx_buf);
        prev1 = count1;
        prev2 = count2;

        HAL_Delay(50);
    }

    Motor1_Set(0);
    Motor2_Set(0);

    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "\r\n  Final: Enc1 = %ld, Enc2 = %ld\r\n", (long)Encoder1_Get(), (long)Encoder2_Get());
    Serial_Print(g_tx_buf);
    Serial_Println("[TEST 4] Done. Check that both counts changed while both motors ran.");
}

/* ============================================================
   Test 5: 位置制御テスト（Issue #31 / 親 #3）
   目標距離 [mm] を入力し、Motor1 + Motor2 をエンコーダで測った距離で制御して、目標に着いたら止める。
   制御器（P 制御）は position_controller.c にあり、ここでは偏差を渡して出力を受け取るだけ。
   ============================================================ */

/* Return: 1=入力できた（*value に値）, 0='q' でキャンセル。数字と Enter だけ受け付ける（BS で 1 文字消す） */
static uint8_t Serial_ReadNumber(uint32_t *value)
{
    uint32_t v = 0U;
    int digits = 0;
    char c = 0;

    while (1)
    {
        if (!Serial_ReceiveChar(&c, HAL_MAX_DELAY)) continue;

        if (c == 'q' || c == 'Q') return 0U;
        if (Serial_IsEnter(c) && digits > 0) { *value = v; return 1U; }
        if (c >= '0' && c <= '9' && digits < 5)         /* 5 桁まで（桁あふれ防止） */
        {
            v = v * 10U + (uint32_t)(c - '0');
            digits++;
            HAL_UART_Transmit(&huart2, (uint8_t *)&c, 1, UART_TIMEOUT);
        }
        else if ((c == 8 || c == 127) && digits > 0)
        {
            v /= 10U;
            digits--;
            Serial_Print("\b \b");
        }
    }
}

static void Test_PositionControl(void)
{
    Serial_Println("\r\n[TEST 5] Position control (Motor1 + Motor2, Encoder1 + Encoder2)");
    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "Enter target distance [mm] (1-%d) then Enter, 'q' to cancel. While running, 'q' stops.\r\n", POS_TARGET_MAX_MM);
    Serial_Print(g_tx_buf);
    Serial_Print("Target [mm] > ");

    uint32_t target = 0U;
    while (1)
    {
        if (!Serial_ReadNumber(&target)) { Serial_Println("\r\nCancelled."); return; }
        if (target >= 1U && target <= (uint32_t)POS_TARGET_MAX_MM) break;
        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "\r\n[!] Out of range. Enter 1-%d.\r\nTarget [mm] > ", POS_TARGET_MAX_MM);
        Serial_Print(g_tx_buf);
    }
    snprintf(g_tx_buf, sizeof(g_tx_buf), "\r\nTarget = %lu mm. Press Enter to start, 'q' to cancel...\r\n",
             (unsigned long)target);
    Serial_Print(g_tx_buf);
    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    /* 左右それぞれに制御器を持つ（今は同じ P ゲイン） */
    PosCtrl ctrl[2];
    PosCtrl_Init(&ctrl[0], POS_KP);
    PosCtrl_Init(&ctrl[1], POS_KP);

    Encoder1_Reset();
    Encoder2_Reset();

    uint8_t done[2] = { 0U, 0U };
    uint8_t stopped = 0U;           /* 1: 'q' で途中停止した */
    float   dist[2] = { 0.0f, 0.0f };
    float   duty[2] = { 0.0f, 0.0f };
    uint32_t t_start = HAL_GetTick();
    uint32_t t_next  = t_start;     /* 次の制御周期の時刻（締め切り） */

    /* 記録用 CSV（# で始まる行はコメント）。制御周期ごとに 1 行出す */
    Serial_Println("# t_ms,target_mm,L_mm,R_mm,L_duty,R_duty");

    while (!(done[0] && done[1]))
    {
        dist[0] = fabsf((float)Encoder1_Get() * MM_PER_COUNT_1);      /* 進んだ距離は常にプラス（マイナスならプラスに補正） */
        dist[1] = fabsf((float)Encoder2_Get() * MM_PER_COUNT_2);
#if !POS_USE_ENC2
        dist[1] = dist[0];                                          /* Encoder2 未接続の間は、左の距離で右も同じように止める */
#endif

        for (int i = 0; i < 2; i++)
        {
            float error = (float)target - dist[i];                  /* 偏差 [mm] */

            if (done[i] || error <= POS_DEADBAND_MM)                /* 着いた、または行き過ぎ → 止めるだけ（後退しない） */
            {
                done[i] = 1U;
                duty[i] = 0.0f;
                continue;
            }

            float out = PosCtrl_Update(&ctrl[i], error);            /* 偏差 → 操作量 [%] */
            if (out < POS_DUTY_MIN)               out = POS_DUTY_MIN;
            if (HAL_GetTick() - t_start < POS_KICK_MS && out < POS_KICK_DUTY)
                out = POS_KICK_DUTY;                                /* 始動時だけ強めに出して、静止摩擦に勝つ */
            if (out > POS_DUTY_MAX)               out = POS_DUTY_MAX;
            duty[i] = out;
        }

        Motor1_Set((int16_t)(int)(duty[0] + 0.5f));
        Motor2_Set((int16_t)(int)(duty[1] + 0.5f));

        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "%lu,%lu,%ld,%ld,%d,%d\r\n",
                 (unsigned long)(HAL_GetTick() - t_start), (unsigned long)target,
                 (long)dist[0], (long)dist[1], (int)(duty[0] + 0.5f), (int)(duty[1] + 0.5f));
        Serial_Print(g_tx_buf);

        /* 次の周期の時刻（締め切り）まで待つ。待っている間に 'q' を確認する。
         * 受信待ちの時間ではなく時刻で待つので、表示の送信時間や 'q' 以外の入力で周期がずれない */
        t_next += POS_LOOP_MS;
        while ((int32_t)(HAL_GetTick() - t_next) < 0)
        {
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
            {
                char key = (char)(huart2.Instance->DR & 0xFFU);
                if (key == 'q' || key == 'Q') { stopped = 1U; break; }
            }
        }
        if (stopped) break;
    }

    Motor1_Set(0);
    Motor2_Set(0);
    if (stopped) Serial_Println("# Stopped by user ('q').");

    /* 止まった後、惰性で動いた分まで含めて最終距離を測る */
    HAL_Delay(500);
    dist[0] = fabsf((float)Encoder1_Get() * MM_PER_COUNT_1);
    dist[1] = fabsf((float)Encoder2_Get() * MM_PER_COUNT_2);
#if !POS_USE_ENC2
    dist[1] = dist[0];
#endif
    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "# Final  L = %ld mm (error %+ld)   R = %ld mm (error %+ld)\r\n",
             (long)dist[0], (long)dist[0] - (long)target,
             (long)dist[1], (long)dist[1] - (long)target);
    Serial_Print(g_tx_buf);
    Serial_Println(stopped ? "[TEST 5] Stopped before reaching the target."
                           : "[TEST 5] Done. Check that the error is within +/-50 mm.");
}

/* ============================================================
   Test 6: 速度制御テスト（Issue #33 / 親 #5）
   目標速度 [mm/s] を入力し、Motor1 + Motor2 をエンコーダで測った速度で PI 制御して、その速度で走らせる。
   目標速度に達して SPD_HOLD_MS（4 秒）たったら止める。途中で 'q' を押しても止める。
   制御器（PI）は speed_controller.c にあり、ここでは偏差を渡して出力を受け取るだけ。
   ============================================================ */
static void Test_SpeedControl(void)
{
    Serial_Println("\r\n[TEST 6] Speed control (Motor1 + Motor2, Encoder1 + Encoder2)");
    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "Enter target speed [mm/s] (1-%d) then Enter, 'q' to cancel.\r\n"
             "Stops %d s after reaching the target speed (within +/-%d%%), or when 'q' is pressed.\r\n",
             SPD_TARGET_MAX_MMPS, (int)(SPD_HOLD_MS / 1000U), (int)(SPD_BAND_RATIO * 100.0f));
    Serial_Print(g_tx_buf);
    Serial_Print("Target [mm/s] > ");

    uint32_t target = 0U;
    while (1)
    {
        if (!Serial_ReadNumber(&target)) { Serial_Println("\r\nCancelled."); return; }
        if (target >= 1U && target <= (uint32_t)SPD_TARGET_MAX_MMPS) break;
        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "\r\n[!] Out of range. Enter 1-%d.\r\nTarget [mm/s] > ", SPD_TARGET_MAX_MMPS);
        Serial_Print(g_tx_buf);
    }
    snprintf(g_tx_buf, sizeof(g_tx_buf), "\r\nTarget = %lu mm/s. Press Enter to start, 'q' to cancel...\r\n",
             (unsigned long)target);
    Serial_Print(g_tx_buf);
    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    /* 左右それぞれに制御器を持つ（今は同じゲイン） */
    SpeedCtrl ctrl[2];
    SpeedCtrl_Init(&ctrl[0], SPD_KP, SPD_KI, SPD_KD, SPD_INTEG_MAX, SPD_D_TAU_S);
    SpeedCtrl_Init(&ctrl[1], SPD_KP, SPD_KI, SPD_KD, SPD_INTEG_MAX, SPD_D_TAU_S);

    Encoder1_Reset();
    Encoder2_Reset();

    const float mm_per_count[2] = { MM_PER_COUNT_1, MM_PER_COUNT_2 };

    /* 速度は、SPD_WINDOW_MS 前のカウントとの差から求める（1 カウントの数え誤差を小さくするため、窓を長めにとる） */
    int32_t  cnt_hist[SPD_HIST_NUM][2];
    uint32_t tick_hist[SPD_HIST_NUM];
    uint32_t hist_n = 0U;                        /* 保存した件数（SPD_HIST_NUM で頭打ち） */

    float    speed[2]   = { 0.0f, 0.0f };        /* 現在速度 [mm/s] */
    float    duty[2]    = { 0.0f, 0.0f };
    float    ref        = 0.0f;                  /* 加速を制限した目標速度 [mm/s] */
    uint8_t  reached    = 0U;
    uint32_t t_reached  = 0U;
    float    sum_speed[2] = { 0.0f, 0.0f };      /* 到達後の速度の合計（平均を出すため） */
    uint32_t sum_n      = 0U;
    uint8_t  stopped    = 0U;                    /* 1: 'q' で止めた */

    uint32_t t_start    = HAL_GetTick();
    uint32_t t_prev     = t_start;
    uint32_t t_next     = t_start;
    uint32_t t_print    = t_start;
    uint32_t raw_n      = 0U;                    /* 生データを保存した件数 */

    /* 記録用 CSV（# で始まる行はコメント）。SPD_PRINT_MS ごとに 1 行出す */
    Serial_Println("# t_ms,target_mmps,ref_mmps,L_mmps,R_mmps,L_duty,R_duty");

    while (1)
    {
        /* 周期を待つ。待っている間に 'q' を確認する */
        t_next += SPD_LOOP_MS;
        while ((int32_t)(HAL_GetTick() - t_next) < 0)
        {
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
            {
                char key = (char)(huart2.Instance->DR & 0xFFU);
                if (key == 'q' || key == 'Q') { stopped = 1U; }
            }
        }
        if (stopped) break;

        uint32_t now = HAL_GetTick();
        float    dt  = (float)(now - t_prev) / 1000.0f;                 /* 実際の経過時間 [s] */
        t_prev = now;

        /* 現在速度を求める */
        int32_t cnt[2] = { Encoder1_Get(), Encoder2_Get() };
        for (uint32_t i = SPD_HIST_NUM - 1U; i > 0U; i--)
        {
            cnt_hist[i][0] = cnt_hist[i - 1U][0];
            cnt_hist[i][1] = cnt_hist[i - 1U][1];
            tick_hist[i]   = tick_hist[i - 1U];
        }
        cnt_hist[0][0] = cnt[0];
        cnt_hist[0][1] = cnt[1];
        tick_hist[0]   = now;
        if (hist_n < SPD_HIST_NUM) hist_n++;

        if (hist_n >= SPD_HIST_NUM)
        {
            float window_s = (float)(tick_hist[0] - tick_hist[SPD_HIST_NUM - 1U]) / 1000.0f;
            for (int i = 0; i < 2; i++)
            {
                float d = (float)(cnt_hist[0][i] - cnt_hist[SPD_HIST_NUM - 1U][i]) * mm_per_count[i];
                speed[i] = fabsf(d) / window_s;                         /* 速度は常にプラス（マイナスならプラスに補正） */
            }
#if !POS_USE_ENC2
            speed[1] = speed[0];                                        /* Encoder2 未接続の間は、左の速度で右も同じように制御する */
#endif
        }

        /* 目標速度は、加速のみ SPD_ACCEL_MMPS2 に制限する */
        if (ref < (float)target)
        {
            ref += SPD_ACCEL_MMPS2 * dt;
            if (ref > (float)target) ref = (float)target;
        }

        /* 到達の判定：左右ともに目標速度の ±SPD_BAND_RATIO 以内になったら到達とし、そこから SPD_HOLD_MS 数える */
        float band = (float)target * SPD_BAND_RATIO;
        if (!reached && hist_n >= SPD_HIST_NUM
            && fabsf(speed[0] - (float)target) <= band && fabsf(speed[1] - (float)target) <= band)
        {
            reached   = 1U;
            t_reached = now;
            Serial_Println("# Reached the target speed. Holding...");
        }
        if (reached)
        {
            sum_speed[0] += speed[0];
            sum_speed[1] += speed[1];
            sum_n++;
            if (now - t_reached >= SPD_HOLD_MS) break;
        }

        /* 速度 PI 制御：偏差 → 操作量 [%] */
        for (int i = 0; i < 2; i++)
        {
            float error;
            float out;

            if (now - t_start < SPD_KICK_MS)
            {
                out = SPD_KICK_DUTY;                                    /* 始動時だけ強めに出して、静止摩擦に勝つ */
                SpeedCtrl_Reset(&ctrl[i]);
                ctrl[i].integ = SPD_KICK_DUTY / SPD_KI;                 /* 積分項が始動 duty と同じ値から始まるようにする（PI へ切り替わる瞬間に duty が落ちて止まるのを防ぐ） */
            }
            else
            {
                error = ref - speed[i];
                out   = SpeedCtrl_Update(&ctrl[i], error, dt);
            }
            if (out < 0.0f)                out = 0.0f;                  /* 後退はしない */
            if (out > SPD_DUTY_MAX)        out = SPD_DUTY_MAX;
            duty[i] = out;
        }
        Motor1_Set((int16_t)(int)(duty[0] + 0.5f));
        Motor2_Set((int16_t)(int)(duty[1] + 0.5f));

        if (raw_n < SPD_RAW_NUM)                                        /* 毎周期の生データを RAM にためる（表示は停止後） */
        {
            s_raw[raw_n].tick = now;
            s_raw[raw_n].cnt  = cnt[0];
            s_raw[raw_n].duty = (uint8_t)(duty[0] + 0.5f);
            raw_n++;
        }

        if (now - t_print >= SPD_PRINT_MS)
        {
            t_print = now;
            snprintf(g_tx_buf, sizeof(g_tx_buf),
                     "%lu,%lu,%ld,%ld,%ld,%d,%d\r\n",
                     (unsigned long)(now - t_start), (unsigned long)target, (long)ref,
                     (long)speed[0], (long)speed[1], (int)(duty[0] + 0.5f), (int)(duty[1] + 0.5f));
            Serial_Print(g_tx_buf);
        }
    }

    Motor1_Set(0);
    Motor2_Set(0);

    if (stopped) Serial_Println("# Stopped by user ('q').");
    else         Serial_Println("# Stopped (hold time elapsed).");

    if (sum_n > 0U)
    {
        float avg[2] = { sum_speed[0] / (float)sum_n, sum_speed[1] / (float)sum_n };
        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "# Average after reaching:  L = %ld mm/s (%+ld%%)   R = %ld mm/s (%+ld%%)   target %lu mm/s\r\n",
                 (long)avg[0], (long)((avg[0] - (float)target) * 100.0f / (float)target),
                 (long)avg[1], (long)((avg[1] - (float)target) * 100.0f / (float)target),
                 (unsigned long)target);
        Serial_Print(g_tx_buf);
    }
    else
    {
        Serial_Println("# The target speed was not reached.");
    }
    /* 生データ（毎周期）。dt_ms = 前の周期との時刻差、dcnt = 前の周期とのカウント差（左）。落ち込みの原因調べ用 */
    Serial_Println("# raw: t_ms,dt_ms,dcnt,duty");
    for (uint32_t k = 1U; k < raw_n; k++)
    {
        snprintf(g_tx_buf, sizeof(g_tx_buf), "%lu,%lu,%ld,%u\r\n",
                 (unsigned long)(s_raw[k].tick - t_start),
                 (unsigned long)(s_raw[k].tick - s_raw[k - 1U].tick),
                 (long)(s_raw[k].cnt - s_raw[k - 1U].cnt),
                 (unsigned)s_raw[k].duty);
        Serial_Print(g_tx_buf);
    }

    Serial_Println("[TEST 6] Done. Check that the speed error is within +/-10%.");
}

/* ============================================================
   Test a: Heading control（向き制御）
   超音波 4 個 → 位置推定 (X, Y) → θ → 向き P 制御 → 左右の目標速度 → 左右別の速度 PI → Motor1 / Motor2。
   'm' を選ぶとモータを回さず、θ と左右の目標速度だけ表示する（符号の確認用）。'q' で停止。
   後退はしない：目標速度が負になる側は 0（その輪は止まり、片輪だけで旋回する。D-02）。
   ============================================================ */
static void Test_HeadingControl(void)
{
    Serial_Println("\r\n[TEST a] Heading control (4 ultrasonic sensors, Motor1 + Motor2, Encoder1 + Encoder2)");
    Serial_Println("Put the target (board) in front of the sensors. theta > 0 : target on the RIGHT -> left wheel faster.");
    Serial_Println("Enter = drive the motors / 'm' = monitor only (motors off) / 'q' = cancel.");

    /* モード選択 */
    uint8_t drive = 0U;
    while (1)
    {
        char c = 0;
        if (!Serial_ReceiveChar(&c, HAL_MAX_DELAY)) continue;
        if (c == 'q' || c == 'Q') { Serial_Println("Cancelled."); return; }
        if (c == 'm' || c == 'M') { drive = 0U; break; }
        if (Serial_IsEnter(c))    { drive = 1U; break; }
    }

    uint32_t base = 0U;                          /* 前後の基準速度 [mm/s]。0 ならその場（片輪）旋回だけ */
    if (drive)
    {
        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "\r\nEnter base speed [mm/s] (0-%d) then Enter, 'q' to cancel. 0 = turn only.\r\nBase [mm/s] > ",
                 SPD_TARGET_MAX_MMPS);
        Serial_Print(g_tx_buf);
        while (1)
        {
            if (!Serial_ReadNumber(&base)) { Serial_Println("\r\nCancelled."); return; }
            if (base <= (uint32_t)SPD_TARGET_MAX_MMPS) break;
            snprintf(g_tx_buf, sizeof(g_tx_buf), "\r\n[!] Out of range. Enter 0-%d.\r\nBase [mm/s] > ", SPD_TARGET_MAX_MMPS);
            Serial_Print(g_tx_buf);
        }
        snprintf(g_tx_buf, sizeof(g_tx_buf), "\r\nBase = %lu mm/s. Press Enter to start, 'q' to cancel...\r\n", (unsigned long)base);
        Serial_Print(g_tx_buf);
        if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }
    }
    else
    {
        Serial_Println("\r\nMonitor only. Motors stay off. 'q' to stop.");
    }

    /* 超音波の準備と接続確認 */
    Ultrasonic_Init();
    uint8_t ok_mask = 0U;
    int check = Ultrasonic_CheckConnection(&ok_mask);
    snprintf(g_tx_buf, sizeof(g_tx_buf), "# ultrasonic check: result=%d ok_mask=0x%02X\r\n", check, ok_mask);
    Serial_Print(g_tx_buf);
    if (drive && check != 0)
    {
        Serial_Println("# [!] Some sensors do not respond. Aborted (motors were not started).");
        return;
    }

    const HeadParam hp = { HEAD_DEAD_RAD, HEAD_K_THETA, HEAD_DIFF_MAX, HEAD_THETA_MAX };
    const float mm_per_count[2] = { MM_PER_COUNT_1, MM_PER_COUNT_2 };

    SpeedCtrl ctrl[2];
    SpeedCtrl_Init(&ctrl[0], SPD_KP, SPD_KI, SPD_KD, SPD_INTEG_MAX, SPD_D_TAU_S);
    SpeedCtrl_Init(&ctrl[1], SPD_KP, SPD_KI, SPD_KD, SPD_INTEG_MAX, SPD_D_TAU_S);
    TargetEst_Reset(HEAD_INIT_Y_MM);
    Encoder1_Reset();
    Encoder2_Reset();

    int32_t  cnt_hist[SPD_HIST_NUM][2];
    uint32_t tick_hist[SPD_HIST_NUM];
    uint32_t hist_n = 0U;
    float    speed[2]  = { 0.0f, 0.0f };         /* 現在速度 [mm/s] */
    float    ref[2]    = { 0.0f, 0.0f };         /* 加速を制限した目標速度 [mm/s]（左右） */
    float    duty[2]   = { 0.0f, 0.0f };
    uint32_t kick_end[2] = { 0U, 0U };           /* この時刻まで始動の強めの duty を出す（0 = 出さない） */

    UsResult us;
    memset(&us, 0, sizeof(us));
    for (int i = 0; i < US_SENSOR_NUM; i++) us.dist_mm[i] = -1.0f;
    float    theta      = 0.0f;
    HeadOut  tgt        = { 0.0f, 0.0f };        /* 向き制御の出力（負も含む） */
    uint8_t  stopped    = 0U;
    uint32_t t_start    = HAL_GetTick();
    uint32_t t_prev     = t_start;
    uint32_t t_next     = t_start;
    uint32_t t_us       = t_start;               /* 次に超音波を鳴らす時刻 */
    uint32_t t_print    = t_start;
    uint32_t t_seen     = t_start;               /* 最後にどれかのセンサが検出した時刻 */
    int      pair_id    = 0;

    Serial_Println("# t_ms,d0,d1,d2,d3,est,X_mm,Y_mm,theta_x10deg,L_ref,R_ref,L_mmps,R_mmps,L_duty,R_duty  (d=-1: invalid)");

    while (1)
    {
        t_next += HEAD_LOOP_MS;
        while ((int32_t)(HAL_GetTick() - t_next) < 0)
        {
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
            {
                char key = (char)(huart2.Instance->DR & 0xFFU);
                if (key == 'q' || key == 'Q') stopped = 1U;
            }
        }
        if (stopped) break;

        uint32_t now = HAL_GetTick();
        float    dt  = (float)(now - t_prev) / 1000.0f;
        t_prev = now;

        /* 超音波：60ms ごとに組を交互に鳴らす */
        if ((int32_t)(now - t_us) >= 0)
        {
            Ultrasonic_Trigger(pair_id);
            pair_id = (pair_id + 1) % US_PAIR_NUM;
            t_us += HEAD_US_PERIOD_MS;
        }

        /* 位置推定 → θ → 向き制御 */
        float dist[US_SENSOR_NUM];
        int   no_resp[US_SENSOR_NUM];
        Ultrasonic_GetResult(dist, no_resp);
        (void)TargetEst_Update(dist, no_resp, &us);
        if (TargetEst_AnyValid(&us)) t_seen = now;
        int detected = (now - t_seen) < HEAD_LOST_MS;      /* どれも検出できない状態が続いたら見失い */

        Heading_Angle(&us, &hp, &theta);
        Heading_Control(theta, (float)base, detected, &hp, &tgt);

        /* 現在速度（Test 6 と同じ。窓の長さは SPD_HIST_NUM x 周期） */
        int32_t cnt[2] = { Encoder1_Get(), Encoder2_Get() };
        for (uint32_t i = SPD_HIST_NUM - 1U; i > 0U; i--)
        {
            cnt_hist[i][0] = cnt_hist[i - 1U][0];
            cnt_hist[i][1] = cnt_hist[i - 1U][1];
            tick_hist[i]   = tick_hist[i - 1U];
        }
        cnt_hist[0][0] = cnt[0];
        cnt_hist[0][1] = cnt[1];
        tick_hist[0]   = now;
        if (hist_n < SPD_HIST_NUM) hist_n++;
        if (hist_n >= SPD_HIST_NUM)
        {
            float window_s = (float)(tick_hist[0] - tick_hist[SPD_HIST_NUM - 1U]) / 1000.0f;
            for (int i = 0; i < 2; i++)
            {
                float d = (float)(cnt_hist[0][i] - cnt_hist[SPD_HIST_NUM - 1U][i]) * mm_per_count[i];
                speed[i] = fabsf(d) / window_s;
            }
#if !POS_USE_ENC2
            speed[1] = speed[0];
#endif
        }

        /* 左右それぞれ：目標速度（後退しないので 0 以上）→ 加速制限 → 速度 PI → duty */
        const float tgt_lr[2] = { tgt.left, tgt.right };
        for (int i = 0; i < 2; i++)
        {
            float t = tgt_lr[i];
            if (t < 0.0f) t = 0.0f;
            if (t > (float)SPD_TARGET_MAX_MMPS) t = (float)SPD_TARGET_MAX_MMPS;

            float prev_ref = ref[i];
            if (ref[i] < t)
            {
                ref[i] += SPD_ACCEL_MMPS2 * dt;
                if (ref[i] > t) ref[i] = t;
            }
            else
            {
                ref[i] = t;                                   /* 減速は制限しない */
            }

            float out;
            if (!drive || ref[i] <= 0.0f)
            {
                out = 0.0f;                                   /* 目標 0：出力 0（積分も捨てる） */
                SpeedCtrl_Reset(&ctrl[i]);
                kick_end[i] = 0U;
            }
            else
            {
                if (prev_ref <= 0.0f) kick_end[i] = now + SPD_KICK_MS;   /* 止まっていた輪が動き出すとき、始動の強めの duty */
                if (kick_end[i] != 0U && (int32_t)(now - kick_end[i]) < 0)
                {
                    out = SPD_KICK_DUTY;
                    SpeedCtrl_Reset(&ctrl[i]);
                    ctrl[i].integ = SPD_KICK_DUTY / SPD_KI;   /* PI へ切り替わる瞬間に duty が落ちないようにする */
                }
                else
                {
                    out = SpeedCtrl_Update(&ctrl[i], ref[i] - speed[i], dt);
                }
            }
            if (out < 0.0f)         out = 0.0f;               /* 後退はしない */
            if (out > SPD_DUTY_MAX) out = SPD_DUTY_MAX;
            duty[i] = out;
        }
        if (drive)
        {
            Motor1_Set((int16_t)(int)(duty[0] + 0.5f));
            Motor2_Set((int16_t)(int)(duty[1] + 0.5f));
        }

        if (now - t_print >= HEAD_PRINT_MS)
        {
            t_print = now;
            snprintf(g_tx_buf, sizeof(g_tx_buf),
                     "%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                     (unsigned long)(now - t_start),
                     (int)us.dist_mm[0], (int)us.dist_mm[1], (int)us.dist_mm[2], (int)us.dist_mm[3],
                     us.estimated, (int)us.x_mm, (int)us.y_mm,
                     (int)(theta * (180.0f / 3.14159265f) * 10.0f),
                     (int)tgt.left, (int)tgt.right, (int)speed[0], (int)speed[1],
                     (int)(duty[0] + 0.5f), (int)(duty[1] + 0.5f));
            Serial_Print(g_tx_buf);
        }
    }

    Motor1_Set(0);
    Motor2_Set(0);
    Serial_Println("# Stopped by user ('q').");
    Serial_Println("[TEST a] Done. Check that theta > 0 (target on the right) makes the left wheel faster.");
}

/* ============================================================
   Test f: Heading response（向きの応答。入力した角度だけ、実際に曲がるかを確かめる）
   超音波は使わない。入力した θ を向き制御へ与え続け、エンコーダで求めた回転角が θ に達したら止める
   （達しないまま HEAD_RESP_MS（最大時間）が過ぎたら FAIL）。基準速度は HEAD_RESP_BASE_MMPS（20 mm/s）で固定。
   前進しながら曲がる。θ が大きく、左右の速度差が基準速度を超える側は、後退しない（D-02）ため 0 になる。
   回転角 [rad] = (左の距離 − 右の距離) ÷ トレッド（右へ曲がると正。θ > 0 と同じ向き）。
   止まった時点のエンコーダ角度は、入力した θ にほぼ等しくなる。確かめるのは床で測った実際の角度との一致で、
   その精度は HEAD_TRACK_MM と MM_PER_COUNT_* で決まる（止めたあとの惰性で、少し余分に回ることがある）。
   ============================================================ */
static void Test_HeadingResponse(void)
{
    Serial_Println("\r\n[TEST f] Heading response (theta is injected, the real turn is measured with the encoders)");
#if !POS_USE_ENC2
    Serial_Println("[!] POS_USE_ENC2 is 0, so the right wheel cannot be measured. Aborted.");
    return;
#endif
    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "Ultrasonic is NOT used. Put the cart on the floor with room to turn. The motors run until the encoder turn reaches theta (max %lu s).\r\n"
             "Track width = %d mm. After it stops, measure the real angle on the floor and compare it with theta.\r\n",
             (unsigned long)(HEAD_RESP_MS / 1000U), (int)HEAD_TRACK_MM);
    Serial_Print(g_tx_buf);

    /* 角度（絶対値）の入力 */
    uint32_t deg = 0U;
    Serial_Print("Enter theta [deg] (1-90) then Enter, 'q' to cancel.\r\nTheta [deg] > ");
    while (1)
    {
        if (!Serial_ReadNumber(&deg)) { Serial_Println("\r\nCancelled."); return; }
        if (deg >= 1U && deg <= 90U) break;
        Serial_Print("\r\n[!] Out of range. Enter 1-90.\r\nTheta [deg] > ");
    }

    /* 向き（θ の符号）の選択 */
    Serial_Print("\r\nDirection: 'r' = target on the RIGHT (theta > 0, expect a right turn) / 'l' = LEFT (theta < 0) / 'q' = cancel > ");
    float sign = 1.0f;
    while (1)
    {
        char c = 0;
        if (!Serial_ReceiveChar(&c, HAL_MAX_DELAY)) continue;
        if (c == 'q' || c == 'Q') { Serial_Println("\r\nCancelled."); return; }
        if (c == 'r' || c == 'R') { sign = 1.0f;  break; }
        if (c == 'l' || c == 'L') { sign = -1.0f; break; }
    }

    const float theta = sign * (float)deg * (3.14159265f / 180.0f);
    const HeadParam hp = { HEAD_DEAD_RAD, HEAD_K_THETA, HEAD_DIFF_MAX, HEAD_THETA_MAX };
    HeadOut tgt = { 0.0f, 0.0f };
    Heading_Control(theta, HEAD_RESP_BASE_MMPS, 1, &hp, &tgt);

    /* 実際に出る目標速度は後退なし（0 以上）。期待する旋回の角速度はそれで決まる */
    float tl = tgt.left;
    float tr = tgt.right;
    if (tl < 0.0f) tl = 0.0f;
    if (tr < 0.0f) tr = 0.0f;
    if (tl > (float)SPD_TARGET_MAX_MMPS) tl = (float)SPD_TARGET_MAX_MMPS;
    if (tr > (float)SPD_TARGET_MAX_MMPS) tr = (float)SPD_TARGET_MAX_MMPS;
    const float rate_rad_s = (tl - tr) / HEAD_TRACK_MM * sign;       /* 目標の方向に回る角速度 [rad/s]（定常。立ち上がりは無視） */
    const float target_rad = (float)deg * (3.14159265f / 180.0f);
    const float rad2deg10  = 180.0f / 3.14159265f * 10.0f;
    if (rate_rad_s <= 0.0f)
    {
        Serial_Println("\r\n[!] theta is inside the dead band (or both wheels get the same target): the cart would not turn. Use a larger theta. Aborted.");
        return;
    }
    const uint32_t expect_ms = (uint32_t)(target_rad / rate_rad_s * 1000.0f);

    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "\r\ntheta = %c%lu deg -> target L=%d R=%d mm/s, expected time to turn = %lu ms (max %lu ms)\r\n"
             "Press Enter to start, 'q' to cancel...\r\n",
             (sign > 0.0f) ? '+' : '-', (unsigned long)deg, (int)tl, (int)tr,
             (unsigned long)expect_ms, (unsigned long)HEAD_RESP_MS);
    Serial_Print(g_tx_buf);
    if (tgt.left < 0.0f || tgt.right < 0.0f || tgt.left > (float)SPD_TARGET_MAX_MMPS || tgt.right > (float)SPD_TARGET_MAX_MMPS)
    {
        snprintf(g_tx_buf, sizeof(g_tx_buf),
                 "[!] Saturated: raw target L=%d R=%d mm/s is outside 0-%d. One wheel stops (no reverse) or hits the speed limit,\r\n"
                 "    so the cart drags the stopped wheel and may turn little or not at all. Use a smaller theta (about 5-15 deg).\r\n",
                 (int)tgt.left, (int)tgt.right, SPD_TARGET_MAX_MMPS);
        Serial_Print(g_tx_buf);
    }
    if (!Serial_WaitEnter()) { Serial_Println("Cancelled."); return; }

    const float mm_per_count[2] = { MM_PER_COUNT_1, MM_PER_COUNT_2 };
    const float tgt_lr[2]       = { tl, tr };

    SpeedCtrl ctrl[2];
    SpeedCtrl_Init(&ctrl[0], SPD_KP, SPD_KI, SPD_KD, SPD_INTEG_MAX, SPD_D_TAU_S);
    SpeedCtrl_Init(&ctrl[1], SPD_KP, SPD_KI, SPD_KD, SPD_INTEG_MAX, SPD_D_TAU_S);
    Encoder1_Reset();
    Encoder2_Reset();

    int32_t  cnt_hist[SPD_HIST_NUM][2];
    uint32_t tick_hist[SPD_HIST_NUM];
    uint32_t hist_n = 0U;
    float    speed[2]  = { 0.0f, 0.0f };
    float    ref[2]    = { 0.0f, 0.0f };
    uint32_t kick_end[2] = { 0U, 0U };
    uint8_t  stopped   = 0U;
    uint8_t  reached   = 0U;                     /* エンコーダの回転角が θ に達した */
    uint32_t t_start   = HAL_GetTick();
    uint32_t t_prev    = t_start;
    uint32_t t_next    = t_start;
    uint32_t t_print   = t_start;
    uint32_t t_end     = t_start;

    Serial_Println("# t_ms,L_cnt,R_cnt,L_ref,R_ref,L_mmps,R_mmps,L_duty,R_duty,turn_x10deg  (turn: + = right)");

    while ((HAL_GetTick() - t_start) < HEAD_RESP_MS)
    {
        t_next += HEAD_LOOP_MS;
        while ((int32_t)(HAL_GetTick() - t_next) < 0)
        {
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
            {
                char key = (char)(huart2.Instance->DR & 0xFFU);
                if (key == 'q' || key == 'Q') stopped = 1U;
            }
        }
        if (stopped) break;

        uint32_t now = HAL_GetTick();
        float    dt  = (float)(now - t_prev) / 1000.0f;
        t_prev = now;

        /* 現在速度（Test a と同じ） */
        int32_t cnt[2] = { Encoder1_Get(), Encoder2_Get() };

        /* 回転角（右へ曲がると正）。目標の方向に θ だけ回ったら止める */
        float turn = ((float)cnt[0] * mm_per_count[0] - (float)cnt[1] * mm_per_count[1]) / HEAD_TRACK_MM;
        if (turn * sign >= target_rad) { reached = 1U; break; }

        for (uint32_t i = SPD_HIST_NUM - 1U; i > 0U; i--)
        {
            cnt_hist[i][0] = cnt_hist[i - 1U][0];
            cnt_hist[i][1] = cnt_hist[i - 1U][1];
            tick_hist[i]   = tick_hist[i - 1U];
        }
        cnt_hist[0][0] = cnt[0];
        cnt_hist[0][1] = cnt[1];
        tick_hist[0]   = now;
        if (hist_n < SPD_HIST_NUM) hist_n++;
        if (hist_n >= SPD_HIST_NUM)
        {
            float window_s = (float)(tick_hist[0] - tick_hist[SPD_HIST_NUM - 1U]) / 1000.0f;
            for (int i = 0; i < 2; i++)
            {
                float d = (float)(cnt_hist[0][i] - cnt_hist[SPD_HIST_NUM - 1U][i]) * mm_per_count[i];
                speed[i] = fabsf(d) / window_s;
            }
        }

        /* 左右それぞれ：目標速度 → 加速制限 → 速度 PID → duty（Test a と同じ） */
        float duty[2];
        for (int i = 0; i < 2; i++)
        {
            float t = tgt_lr[i];
            float prev_ref = ref[i];
            if (ref[i] < t)
            {
                ref[i] += SPD_ACCEL_MMPS2 * dt;
                if (ref[i] > t) ref[i] = t;
            }
            else
            {
                ref[i] = t;
            }

            float out;
            if (ref[i] <= 0.0f)
            {
                out = 0.0f;
                SpeedCtrl_Reset(&ctrl[i]);
                kick_end[i] = 0U;
            }
            else
            {
                if (prev_ref <= 0.0f) kick_end[i] = now + SPD_KICK_MS;
                if (kick_end[i] != 0U && (int32_t)(now - kick_end[i]) < 0)
                {
                    out = SPD_KICK_DUTY;
                    SpeedCtrl_Reset(&ctrl[i]);
                    ctrl[i].integ = SPD_KICK_DUTY / SPD_KI;
                }
                else
                {
                    out = SpeedCtrl_Update(&ctrl[i], ref[i] - speed[i], dt);
                }
            }
            if (out < 0.0f)         out = 0.0f;
            if (out > SPD_DUTY_MAX) out = SPD_DUTY_MAX;
            duty[i] = out;
        }
        Motor1_Set((int16_t)(int)(duty[0] + 0.5f));
        Motor2_Set((int16_t)(int)(duty[1] + 0.5f));

        if (now - t_print >= HEAD_PRINT_MS)
        {
            t_print = now;
            snprintf(g_tx_buf, sizeof(g_tx_buf), "%lu,%ld,%ld,%d,%d,%d,%d,%d,%d,%d\r\n",
                     (unsigned long)(now - t_start), (long)cnt[0], (long)cnt[1],
                     (int)ref[0], (int)ref[1], (int)speed[0], (int)speed[1],
                     (int)(duty[0] + 0.5f), (int)(duty[1] + 0.5f), (int)(turn * rad2deg10));
            Serial_Print(g_tx_buf);
        }
    }

    t_end = HAL_GetTick();
    Motor1_Set(0);
    Motor2_Set(0);
    if (stopped) { Serial_Println("# Stopped by user ('q'). No judgement."); return; }

    /* 惰性が止まってから、最終的な回転角を求める */
    HAL_Delay(HEAD_RESP_SETTLE_MS);
    const int32_t c1 = Encoder1_Get();
    const int32_t c2 = Encoder2_Get();
    const float   dl = (float)c1 * MM_PER_COUNT_1;
    const float   dr = (float)c2 * MM_PER_COUNT_2;
    const float   turn_rad = (dl - dr) / HEAD_TRACK_MM;

    snprintf(g_tx_buf, sizeof(g_tx_buf),
             "# result: L=%ld cnt (%d mm), R=%ld cnt (%d mm), time = %lu ms\r\n"
             "# turn: theta = %d, encoder = %d (x0.1 deg, + = right)\r\n",
             (long)c1, (int)dl, (long)c2, (int)dr, (unsigned long)(t_end - t_start),
             (int)(sign * target_rad * rad2deg10), (int)(turn_rad * rad2deg10));
    Serial_Print(g_tx_buf);

    /* 判定：θ まで回れたか。実際の角度の一致は、床で測って確かめる */
    const char *verdict;
    if (!reached)
    {
        verdict = (turn_rad * sign <= 0.0f)
                      ? "FAIL (turned the WRONG way or not at all: check wheel/encoder direction)"
                      : "FAIL (did not reach theta within the max time: raise HEAD_RESP_MS or the speed)";
    }
    else
    {
        verdict = "PASS (the encoder turn reached theta). Now measure the real angle on the floor.";
    }
    snprintf(g_tx_buf, sizeof(g_tx_buf), "[TEST f] %s\r\n", verdict);
    Serial_Print(g_tx_buf);
    Serial_Println("[TEST f] Real angle should be about theta (it can be a little larger: the cart coasts after the stop).");
}

/* ============================================================
   Serial（原本のまま）
   ============================================================ */
static void Serial_Print(const char *str)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)str, (uint16_t)strlen(str), UART_TIMEOUT);
}

static void Serial_Println(const char *str)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)str, (uint16_t)strlen(str), UART_TIMEOUT);
    HAL_UART_Transmit(&huart2, (uint8_t *)"\r\n", 2, UART_TIMEOUT);
}

/* Return: 1=received, 0=timeout */
static uint8_t Serial_ReceiveChar(char *c, uint32_t timeout_ms)
{
    return (HAL_UART_Receive(&huart2, (uint8_t *)c, 1, timeout_ms) == HAL_OK) ? 1U : 0U;
}

/* 直前に受け取った改行文字（13 or 10）。0 = 直前は改行ではない。CRLF / LFCR を 1 回の Enter にするために使う */
static char s_last_eol = 0;

/* c が Enter なら 1。CR+LF（または LF+CR）の 2 文字目は対の文字なので 0（読み捨て）。
   CR だけ・LF だけの端末は、1 文字ごとに Enter として扱う */
static uint8_t Serial_IsEnter(char c)
{
    if (c == 13 || c == 10)
    {
        if (s_last_eol != 0 && s_last_eol != c)
        {
            s_last_eol = 0;     /* 対の文字（CRLF の LF など）。Enter としては数えない */
            return 0U;
        }
        s_last_eol = c;
        return 1U;
    }
    s_last_eol = 0;
    return 0U;
}

/* 開始待ち: Enter（CR または LF）で 1、'q' / 'Q' で 0 を返す。それ以外の入力は無視して待ち続ける */
static uint8_t Serial_WaitEnter(void)
{
    char c = 0;
    while (1)
    {
        if (!Serial_ReceiveChar(&c, HAL_MAX_DELAY)) continue;
        if (Serial_IsEnter(c)) return 1U;
        if (c == 'q' || c == 'Q') return 0U;
    }
}
