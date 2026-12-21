//====================================//
// インクルード
//====================================//
#include "benchWheel.h"
#if ROBOTRACE_BENCH_WHEEL
#include "main.h"
#include "control.h"
#include "encoder.h"
#include "battery.h"
#include "BMI088.h"
#include "motor.h"
#include "switch.h"
#include <math.h>
//====================================//
// グローバル変数の宣言、定義
//====================================//
enum {
    BENCH_PERIOD_MS = 5, BENCH_BASELINE_MS = 500, BENCH_RAMP_MS = 350,
    BENCH_PLATEAU_MS = 5000, BENCH_COAST_MS = 500,
    BENCH_DRIVE_END_MS = BENCH_BASELINE_MS + BENCH_RAMP_MS + BENCH_PLATEAU_MS,
    BENCH_END_MS = BENCH_DRIVE_END_MS + BENCH_COAST_MS,
    BENCH_COMMAND_STEP = 100, BENCH_WALL_TOLERANCE_MS = 20,
    BENCH_ROWS = BENCH_END_MS / BENCH_PERIOD_MS,
    BENCH_VOLTAGE_MIN_MV = 7500, BENCH_VOLTAGE_MAX_MV = 8500,
    BENCH_SPEED_LIMIT_PULSE_MS = PULSE_METER * 35 / 10000,
    BENCH_ARM_HOLD_MS = 1000, BENCH_RELEASE_MS = 350
};
enum { BENCH_WAIT, BENCH_READY, BENCH_ARMED, BENCH_ACTIVE, BENCH_DONE, BENCH_ABORTED };
enum { BENCH_OK, BENCH_BUTTON, BENCH_VOLTAGE, BENCH_IMU, BENCH_SPEED, BENCH_STARTUP,
       BENCH_IWDG_FREEZE, BENCH_DEADLINE };
typedef struct {
    int16_t accelZ_mg, leftPulsePerMs, rightPulsePerMs;
    uint16_t voltage_mV;
    uint8_t leftCompare, rightCompare;
} BenchRow;
typedef struct {
    uint32_t magic, version, state, reason, count, periodMs, pulsePerMeter, command;
    uint32_t timerCounts, commandCeiling;
    BenchRow rows[BENCH_ROWS];
} BenchCapture;
_Static_assert(sizeof(BenchRow) == 10 && sizeof(BenchCapture) == 40 + BENCH_ROWS * 10, "Bench dump layout");
_Static_assert(ROBOTRACE_BENCH_WHEEL_COMMAND == 200,
               "This bench profile only permits 0, 100, and 200");
volatile BenchCapture benchWheelCapture;
volatile uint32_t benchFreezeAtInit;  // 電源投入後、計測初期化前のDBGMCU_APB1_FZ
volatile uint32_t benchFreezeAtAbort; // 初めてIWDGの停止設定を検出したときの値
static volatile bool benchEnabled;
static uint16_t releasedMs, heldMs, elapsedMs;
static uint32_t captureStartTick;
static bool selectionReleased;
static bool watchdogStarted;
//====================================//
// プロトタイプ宣言
//====================================//
static void benchStop(uint32_t state, uint32_t reason);

/////////////////////////////////////////////////////////////////////
// モジュール名 benchStop
// 処理概要     左右のPWM出力をゼロにしてから終了状態を公開する
// 引数         state: 終了状態、reason: 停止理由
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void benchStop(uint32_t state, uint32_t reason)
{
    motorCommandOut(0, 0);
    benchWheelCapture.reason = reason;
    __DMB();
    benchWheelCapture.state = state;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 benchWheelInit
// 処理概要     モーターを停止したまま回収ヘッダーと独立ウォッチドッグを初期化する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void benchWheelInit(void)
{
    benchWheelCapture.magic = 0x32425652U; // "RVB2"
    benchWheelCapture.version = 2;
    benchWheelCapture.periodMs = BENCH_PERIOD_MS;
    benchWheelCapture.pulsePerMeter = PULSE_METER;
    benchWheelCapture.command = 0U;
    benchWheelCapture.timerCounts = MOTOR_PERIOD + 1U;
    benchWheelCapture.commandCeiling = ROBOTRACE_BENCH_WHEEL_COMMAND;
    motorCommandOut(0, 0);
    setADC2Standby(false);
    if (!modeDSP || MOTOR_PERIOD == 0U || MOTOR_PERIOD > UINT8_MAX || !setSetupIMUActive(true)) {
        benchStop(BENCH_ABORTED, BENCH_STARTUP);
        return;
    }

    // CPU停止時もIWDGを止めず、1ms処理が止まればリセットする。
    benchFreezeAtInit = DBGMCU->APB1FZ;
    DBGMCU->APB1FZ &= ~DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCCU;
    IWDG->KR = 0x5555U;
    IWDG->PR = 0U;   // LSI / 4
    IWDG->RLR = 4095U; // 32kHzで約512ms。LSIの偏差により前後する。
    uint32_t start = HAL_GetTick();
    while (IWDG->SR != 0U) {
        if ((uint32_t)(HAL_GetTick() - start) > 50U) {
            benchStop(BENCH_ABORTED, BENCH_STARTUP);
            return;
        }
    }
    IWDG->KR = 0xAAAAU;
    watchdogStarted = true;
    __DMB();
    benchEnabled = true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 benchWheelTick
// 処理概要     物理ボタンだけで1回の空転試験を開始し、停止・空転中の値を5msごとに記録する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void benchWheelTick(void)
{
    if (!benchEnabled) return;
    const uint32_t freeze = DBGMCU->APB1FZ;
    if ((freeze & DBGMCU_APB1_FZ_DBG_IWDG_STOP) != 0U) {
        if (benchFreezeAtAbort == 0U) benchFreezeAtAbort = freeze;
        DBGMCU->APB1FZ &= ~DBGMCU_APB1_FZ_DBG_IWDG_STOP;
        benchStop(BENCH_ABORTED, BENCH_IWDG_FREEZE);
    }
    if (watchdogStarted) IWDG->KR = 0xAAAAU;
    uint32_t state = benchWheelCapture.state;
    if (state == BENCH_DONE || state == BENCH_ABORTED) return;

    getVref();
    updateBatteryVoltage();
    getEncoder();
    setEncoderVal();
    getSwitches();
    const bool neutral = swValTact == SW_NONE && swValMainTact == SW_NONE;
    const bool center = swValTact == SW_PUSH && swValMainTact == SW_NONE;
    const bool voltageOk = batteryVoltageValid && batteryVoltage_V >= BENCH_VOLTAGE_MIN_MV / 1000.0f &&
                           batteryVoltage_V <= BENCH_VOLTAGE_MAX_MV / 1000.0f;
    if (state == BENCH_WAIT) {
        if (neutral && voltageOk && ++releasedMs >= BENCH_RELEASE_MS) {
            selectionReleased = true;
            benchWheelCapture.state = BENCH_READY;
        } else if (!neutral || !voltageOk) {
            releasedMs = 0;
        }
        return;
    }
    if (state == BENCH_READY) {
        if (neutral) selectionReleased = true;
        if (swValMainTact == SW_NONE && (swValTact == SW_UP || swValTact == SW_DOWN)) {
            uint32_t selected = benchWheelCapture.command;
            if (selectionReleased && swValTact == SW_UP && selected < benchWheelCapture.commandCeiling) {
                benchWheelCapture.command = selected + BENCH_COMMAND_STEP;
            } else if (selectionReleased && swValTact == SW_DOWN && selected >= BENCH_COMMAND_STEP) {
                benchWheelCapture.command = selected - BENCH_COMMAND_STEP;
            }
            selectionReleased = false;
        }
        if (center && voltageOk && ++heldMs >= BENCH_ARM_HOLD_MS) benchWheelCapture.state = BENCH_ARMED;
        else if (!center || !voltageOk) heldMs = 0;
        return;
    }
    if (state == BENCH_ARMED) {
        if (!voltageOk || (!center && !neutral)) {
            benchStop(BENCH_ABORTED, voltageOk ? BENCH_BUTTON : BENCH_VOLTAGE);
        } else if (neutral) {
            // ボタンから手を離して静止した状態から記録する。
            captureStartTick = HAL_GetTick();
            benchWheelCapture.state = BENCH_ACTIVE;
        }
        return;
    }

    if (!neutral || !voltageOk ||
        encCurrentL > BENCH_SPEED_LIMIT_PULSE_MS || encCurrentR > BENCH_SPEED_LIMIT_PULSE_MS ||
        encCurrentL < -BENCH_SPEED_LIMIT_PULSE_MS || encCurrentR < -BENCH_SPEED_LIMIT_PULSE_MS) {
        benchStop(BENCH_ABORTED, !neutral ? BENCH_BUTTON : !voltageOk ? BENCH_VOLTAGE : BENCH_SPEED);
        return;
    }
    if ((uint32_t)(HAL_GetTick() - captureStartTick) > (uint32_t)elapsedMs + BENCH_WALL_TOLERANCE_MS) {
        benchStop(BENCH_ABORTED, BENCH_DEADLINE);
        return;
    }
    if (elapsedMs >= BENCH_END_MS) {
        benchStop(BENCH_DONE, BENCH_OK);
        return;
    }
    if (!BMI088getAccele() || !isfinite(BMI088val.accele.z) || fabsf(BMI088val.accele.z) > 24.0f) {
        benchStop(BENCH_ABORTED, BENCH_IMU);
        return;
    }
    int16_t command = 0;
    if (elapsedMs >= BENCH_BASELINE_MS && elapsedMs < BENCH_DRIVE_END_MS) {
        uint16_t ramp = elapsedMs - BENCH_BASELINE_MS;
        command = ramp < BENCH_RAMP_MS ?
            (int16_t)(ramp * benchWheelCapture.command / BENCH_RAMP_MS) :
            (int16_t)benchWheelCapture.command;
    }
    motorCommandOut(command, command);
    if (elapsedMs % BENCH_PERIOD_MS == 0U) {
        const uint32_t index = benchWheelCapture.count;
        benchWheelCapture.rows[index] = (BenchRow){
            (int16_t)lroundf(BMI088val.accele.z * 1000.0f),
            encCurrentL, encCurrentR, (uint16_t)lroundf(batteryVoltage_V * 1000.0f),
            (uint8_t)__HAL_TIM_GET_COMPARE(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_L),
            (uint8_t)__HAL_TIM_GET_COMPARE(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_R)
        };
        benchWheelCapture.count = index + 1U;
    }
    ++elapsedMs;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 benchWheelLoop
// 処理概要     試験の状態が変わったときだけ画面を更新する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void benchWheelLoop(void)
{
    static uint32_t shown = UINT32_MAX, shownCommand = UINT32_MAX;
    const uint32_t state = benchWheelCapture.state;
    const uint32_t command = benchWheelCapture.command;
    static const char *const status[] = {
        "Wait for 7.5-8.5 V", "Hold center 1 s", "Release to start",
        "Running: press stop", "Done: keep powered", "Aborted: PWM zero"
    };
    if (modeDSP && (shown != state || shownCommand != command) && state <= BENCH_ABORTED) {
        shown = state;
        shownCommand = command;
        ssd1306_Fill(Black);
        ssd1306_SetCursor(0, 0);
        ssd1306_printf(Font_6x8, "BENCH: WHEELS UP");
        ssd1306_SetCursor(0, 18);
        ssd1306_printf(Font_6x8, "%s", status[state]);
        ssd1306_SetCursor(0, 34);
        ssd1306_printf(Font_6x8, state == BENCH_READY ? "Cmd %3lu: Up/Down" : "Cmd %3lu", (unsigned long)command);
        ssd1306_UpdateScreen();
    }
    __WFI();
}
#endif
