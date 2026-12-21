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
#if ROBOTRACE_BENCH_WHEEL_CURRENT
#include "lineSensor.h"
_Static_assert(ROBOTRACE_BENCH_WHEEL_COMMAND == 400, "Current bench is capped at command 400");
enum { BENCH_CURRENT_CAL_START = 100, BENCH_CURRENT_CAL_END = 500,
       BENCH_CURRENT_CAL_COUNT_MIN = 300, BENCH_CURRENT_ADC_VALID_L = 1,
       BENCH_CURRENT_ADC_VALID_R = 2, BENCH_CURRENT_VREFINT_SEEN = 4 };
#endif
#ifndef ROBOTRACE_BENCH_WHEEL_SPEED_MM_S
#define ROBOTRACE_BENCH_WHEEL_SPEED_MM_S 3500
#endif
_Static_assert(ROBOTRACE_BENCH_WHEEL_SPEED_MM_S == 3500 ||
               ROBOTRACE_BENCH_WHEEL_SPEED_MM_S == 4500, "Reviewed bench speed caps only");
#ifndef ROBOTRACE_BENCH_WHEEL_MIN_MV
#define ROBOTRACE_BENCH_WHEEL_MIN_MV 7500
#endif
_Static_assert(ROBOTRACE_BENCH_WHEEL_MIN_MV == 7500 ||
               ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000, "Reviewed bench voltage thresholds only");
//====================================//
// グローバル変数の宣言、定義
//====================================//
enum {
    BENCH_PERIOD_MS = 5, BENCH_BASELINE_MS = 500, BENCH_RAMP_MS = 350,
    BENCH_PLATEAU_MS = 5000, BENCH_COAST_MS = 500,
    BENCH_DRIVE_END_MS = BENCH_BASELINE_MS + BENCH_RAMP_MS + BENCH_PLATEAU_MS,
    BENCH_POINT_MS = BENCH_DRIVE_END_MS + BENCH_COAST_MS,
    BENCH_COMMAND_STEP = 100, BENCH_WALL_TOLERANCE_MS = 20,
    BENCH_POINT_COUNT = ROBOTRACE_BENCH_WHEEL_COMMAND / BENCH_COMMAND_STEP + 1,
    BENCH_END_MS = BENCH_POINT_MS * BENCH_POINT_COUNT,
    BENCH_ROWS_PER_POINT = BENCH_PLATEAU_MS / BENCH_PERIOD_MS,
    BENCH_ROWS = BENCH_ROWS_PER_POINT * BENCH_POINT_COUNT,
    BENCH_VOLTAGE_MIN_MV = ROBOTRACE_BENCH_WHEEL_MIN_MV, BENCH_VOLTAGE_MAX_MV = 8500,
    BENCH_ADC_MAX_AGE_MS = 5,
    BENCH_SPEED_LIMIT_PULSE_MS = PULSE_METER * ROBOTRACE_BENCH_WHEEL_SPEED_MM_S / 1000000,
    BENCH_ARM_HOLD_MS = 1000, BENCH_RELEASE_MS = 350, BENCH_SETTLE_MS = 100,
    BENCH_ARM_RELEASE_MS = 80, BENCH_ARM_CANCEL_MS = 80, BENCH_ARM_TIMEOUT_MS = 10000,
    BENCH_NEUTRAL_ADC_MIN = 3800,
    BENCH_STALL_MS = 250, BENCH_FORWARD_PULSE_MIN = 2,
    BENCH_ADVANCE_MIN_MV = 7650, BENCH_ADVANCE_MAX_MV = 8350,
    BENCH_ADVANCE_PREV_PEAK = PULSE_METER * 30 / 10000, // 3.0 m/s
    BENCH_ADVANCE_PREDICTED_PEAK = PULSE_METER * 325 / 100000, // 3.25 m/s
    BENCH_ADVANCE_MIN_GAIN = PULSE_METER * 30 / 100000 // 0.30 m/s
};
enum { BENCH_WAIT, BENCH_READY, BENCH_ARMED, BENCH_ACTIVE, BENCH_DONE, BENCH_ABORTED };
enum { BENCH_OK, BENCH_BUTTON, BENCH_VOLTAGE, BENCH_IMU, BENCH_SPEED, BENCH_STARTUP,
       BENCH_IWDG_FREEZE, BENCH_DEADLINE, BENCH_SETTLE, BENCH_SPEED_MARGIN, BENCH_VOLTAGE_MARGIN,
       BENCH_NO_MOTION, BENCH_RELEASE_TIMEOUT };
typedef struct {
    int16_t accelZ_mg, leftPulsePerMs, rightPulsePerMs;
    uint16_t voltage_mV;
    uint8_t leftCompare, rightCompare;
#if ROBOTRACE_BENCH_WHEEL_CURRENT
    uint16_t currentLeftQ4, currentRightQ4, currentVref_mV, currentFlags;
#endif
} BenchRow;
typedef struct {
    uint16_t peakLeftPulsePerMs, peakRightPulsePerMs, minVoltage_mV, maxVoltage_mV;
} BenchPointStats;
typedef struct {
    uint32_t magic, version, state, reason, count, periodMs, pulsePerMeter, command;
    uint32_t timerCounts, commandCeiling, pointCount;
#if ROBOTRACE_BENCH_WHEEL_CURRENT
    uint32_t voltageFloor_mV, speedCap_mm_s, currentZeroLeftQ4, currentZeroRightQ4;
    uint32_t currentZeroCountL, currentZeroCountR;
#endif
    BenchPointStats points[BENCH_POINT_COUNT];
    BenchRow rows[BENCH_ROWS];
} BenchCapture;
#if ROBOTRACE_BENCH_WHEEL_CURRENT
_Static_assert(sizeof(BenchRow) == 18 && sizeof(BenchPointStats) == 8 &&
               sizeof(BenchCapture) == 68 + BENCH_POINT_COUNT * 8 + BENCH_ROWS * 18, "RVB4 dump layout");
#else
_Static_assert(sizeof(BenchRow) == 10 && sizeof(BenchPointStats) == 8 &&
               sizeof(BenchCapture) == 44 + BENCH_POINT_COUNT * 8 + BENCH_ROWS * 10, "RVB3 dump layout");
#endif
_Static_assert(ROBOTRACE_BENCH_WHEEL_COMMAND >= 200 && ROBOTRACE_BENCH_WHEEL_COMMAND <= 1000 &&
               ROBOTRACE_BENCH_WHEEL_COMMAND % BENCH_COMMAND_STEP == 0,
               "Bench ceiling must be a reviewed 100-unit step between 200 and 1000");
volatile BenchCapture benchWheelCapture;
volatile uint32_t benchFreezeAtInit;  // 電源投入後、計測初期化前のDBGMCU_APB1_FZ
volatile uint32_t benchFreezeAtAbort; // 初めてIWDGの停止設定を検出したときの値
volatile uint32_t benchButtonAbortState, benchButtonAbortKeys, benchButtonAbortAdc, benchButtonAbortElapsedMs;
static volatile bool benchEnabled;
static uint16_t releasedMs, heldMs, stoppedMs, slowLeftMs, slowRightMs;
static uint16_t armReleaseMs, armDirectionMs, armWaitMs;
static uint32_t elapsedMs, captureStartTick;
static bool watchdogStarted;
static uint32_t benchBatterySequence, benchBatterySeenMs;
static bool benchBatterySeen, benchBatteryRawOk;
#if ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000
static float benchBatteryRawV;
#endif
enum { BENCH_ADC_OK, BENCH_ADC_INVALID, BENCH_ADC_STALE };
volatile uint32_t benchBatteryFault;
#if ROBOTRACE_BENCH_WHEEL_CURRENT
static uint32_t currentLastWindow, currentZeroSumL, currentZeroSumR;

// The two estimates keep their native signs. An old/clipped window is not a measurement.
static uint16_t benchReadCurrent(uint16_t *left, uint16_t *right)
{
    uint16_t flags;
    const uint32_t sequence = Motor_ReadBenchCurrentWindow(left, right, &flags);
    if (sequence == currentLastWindow) flags = 0;
    currentLastWindow = sequence;
    const uint16_t reference = lineSensorVrefSample;
    if (reference > 0U && reference <= 4095U) flags |= BENCH_CURRENT_VREFINT_SEEN;
    return flags;
}

static void benchCurrentZero(uint32_t phaseMs)
{
    if (phaseMs >= BENCH_CURRENT_CAL_START && phaseMs < BENCH_CURRENT_CAL_END) {
        if (encCurrentL != 0 || encCurrentR != 0) return;
        uint16_t left, right;
        const uint16_t flags = benchReadCurrent(&left, &right);
        if ((flags & BENCH_CURRENT_ADC_VALID_L) && left >= 1024U * 16U && left <= 3072U * 16U) {
            currentZeroSumL += left;
            ++benchWheelCapture.currentZeroCountL;
        }
        if ((flags & BENCH_CURRENT_ADC_VALID_R) && right >= 1024U * 16U && right <= 3072U * 16U) {
            currentZeroSumR += right;
            ++benchWheelCapture.currentZeroCountR;
        }
    } else if (phaseMs == BENCH_CURRENT_CAL_END) {
        const uint32_t nL = benchWheelCapture.currentZeroCountL, nR = benchWheelCapture.currentZeroCountR;
        if (nL >= BENCH_CURRENT_CAL_COUNT_MIN) benchWheelCapture.currentZeroLeftQ4 = (currentZeroSumL + nL / 2) / nL;
        if (nR >= BENCH_CURRENT_CAL_COUNT_MIN) benchWheelCapture.currentZeroRightQ4 = (currentZeroSumR + nR / 2) / nR;
    }
}
#endif

// Update the filter once per completed DMA frame; fail closed on invalid or old data.
static bool benchBatteryHealthy(void)
{
    uint16_t rawAd;
    const uint32_t sequence = Control_GetBenchBatteryFrame(&rawAd);
    const uint32_t now = HAL_GetTick();
    if (sequence != benchBatterySequence) {
        benchBatterySequence = sequence;
        benchBatterySeenMs = now;
        benchBatterySeen = true;
        getVref();
        const float voltage = AD2VOLTAGE(rawAd);
#if ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000
        benchBatteryRawV = voltage;
#endif
        benchBatteryRawOk = isfinite(voltage) && voltage >= BATTERY_VOLTAGE_MIN_VALID_V &&
                            voltage <= BATTERY_VOLTAGE_MAX_VALID_V;
        if (!benchBatteryRawOk) {
            batteryVoltageValid = false;
        } else if (!batteryVoltageValid) {
            batteryVoltage_V = voltage;
            batteryVoltageValid = true;
        } else {
            batteryVoltage_V += BATTERY_VOLTAGE_LPF_COEF * (voltage - batteryVoltage_V);
        }
    }
    if (!benchBatterySeen || now - benchBatterySeenMs >= BENCH_ADC_MAX_AGE_MS) {
        benchBatteryFault = BENCH_ADC_STALE;
        batteryVoltageValid = false;
        return false;
    }
    benchBatteryFault = benchBatteryRawOk ? BENCH_ADC_OK : BENCH_ADC_INVALID;
    return benchBatteryRawOk;
}
//====================================//
// プロトタイプ宣言
//====================================//
static void benchStop(uint32_t state, uint32_t reason);

static bool benchAdvanceVoltageOk(BenchPointStats previous)
{
    // Sentinel min UINT16_MAX, unset max and inconsistent extrema cannot authorize a new point.
    if (previous.minVoltage_mV > previous.maxVoltage_mV ||
        previous.maxVoltage_mV > BENCH_ADVANCE_MAX_MV) {
        return false;
    }
#if ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000
    return previous.minVoltage_mV > BENCH_VOLTAGE_MIN_MV;
#else
    return previous.minVoltage_mV >= BENCH_ADVANCE_MIN_MV;
#endif
}

/////////////////////////////////////////////////////////////////////
// モジュール名 benchStop
// 処理概要     左右のPWM出力をゼロにしてから終了状態を公開する
// 引数         state: 終了状態、reason: 停止理由
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void benchStop(uint32_t state, uint32_t reason)
{
    motorCommandOut(0, 0);
    if (reason == BENCH_BUTTON) {
        benchButtonAbortState = benchWheelCapture.state;
        benchButtonAbortKeys = ((uint32_t)swValMainTact << 8) | swValTact;
        benchButtonAbortAdc = swValTactAD;
        benchButtonAbortElapsedMs = elapsedMs;
    }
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
#if ROBOTRACE_BENCH_WHEEL_CURRENT
    benchWheelCapture.magic = 0x34425652U; // "RVB4"
    benchWheelCapture.version = 4;
    benchWheelCapture.voltageFloor_mV = BENCH_VOLTAGE_MIN_MV;
    benchWheelCapture.speedCap_mm_s = ROBOTRACE_BENCH_WHEEL_SPEED_MM_S;
    benchWheelCapture.currentZeroLeftQ4 = benchWheelCapture.currentZeroRightQ4 = UINT16_MAX;
#else
    benchWheelCapture.magic = 0x33425652U; // "RVB3"
    benchWheelCapture.version = 3;
#endif
    benchWheelCapture.periodMs = BENCH_PERIOD_MS;
    benchWheelCapture.pulsePerMeter = PULSE_METER;
    benchWheelCapture.command = 0U;
    benchWheelCapture.timerCounts = MOTOR_PERIOD + 1U;
    benchWheelCapture.commandCeiling = ROBOTRACE_BENCH_WHEEL_COMMAND;
    benchWheelCapture.pointCount = BENCH_POINT_COUNT;
    for (uint32_t point = 0; point < BENCH_POINT_COUNT; ++point) {
        benchWheelCapture.points[point].minVoltage_mV = UINT16_MAX;
    }
    motorCommandOut(0, 0);
    setADC2Standby(false);
    uint16_t ignoredRawAd;
    benchBatterySequence = Control_GetBenchBatteryFrame(&ignoredRawAd);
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

    const bool batteryHealthy = benchBatteryHealthy();
    getEncoder();
    setEncoderVal();
    getSwitches();
    const bool neutral = swValTact == SW_NONE && swValMainTact == SW_NONE;
    const bool center = swValTact == SW_PUSH && swValMainTact == SW_NONE;
    const bool released = neutral && swValTactAD >= BENCH_NEUTRAL_ADC_MIN;
    const bool voltageOk = batteryHealthy && batteryVoltageValid &&
                           batteryVoltage_V <= BENCH_VOLTAGE_MAX_MV / 1000.0f &&
#if ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000
                           benchBatteryRawV > BENCH_VOLTAGE_MIN_MV / 1000.0f &&
                           batteryVoltage_V > BENCH_VOLTAGE_MIN_MV / 1000.0f;
#else
                           batteryVoltage_V >= BENCH_VOLTAGE_MIN_MV / 1000.0f;
#endif
    if (state == BENCH_WAIT) {
        if (released && voltageOk && ++releasedMs >= BENCH_RELEASE_MS) {
            benchWheelCapture.state = BENCH_READY;
        } else if (!released || !voltageOk) {
            releasedMs = 0;
        }
        return;
    }
    if (state == BENCH_READY) {
        if (center && voltageOk && ++heldMs >= BENCH_ARM_HOLD_MS) {
            armReleaseMs = armDirectionMs = armWaitMs = 0U;
            benchWheelCapture.state = BENCH_ARMED;
        } else if (!center || !voltageOk) {
            heldMs = 0U;
        }
        return;
    }
    if (state == BENCH_ARMED) {
        if (swValMainTact != SW_NONE || !voltageOk) {
            benchStop(BENCH_ABORTED, voltageOk ? BENCH_BUTTON : BENCH_VOLTAGE);
            return;
        }
        if (++armWaitMs >= BENCH_ARM_TIMEOUT_MS) {
            benchStop(BENCH_ABORTED, BENCH_RELEASE_TIMEOUT);
            return;
        }
        // PWMゼロのまま、中央ボタンを離した際の中間ADC値と接点の揺れが収まるまで待つ。
        if (swValTact != SW_NONE && !center) {
            if (++armDirectionMs >= BENCH_ARM_CANCEL_MS) {
                benchStop(BENCH_ABORTED, BENCH_BUTTON);
                return;
            }
        } else {
            armDirectionMs = 0U;
        }
        if (released) {
            if (++armReleaseMs >= BENCH_ARM_RELEASE_MS) {
                captureStartTick = HAL_GetTick();
                benchWheelCapture.state = BENCH_ACTIVE;
            }
        } else {
            armReleaseMs = 0U;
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
        if (stoppedMs < BENCH_SETTLE_MS) benchStop(BENCH_ABORTED, BENCH_SETTLE);
        else benchStop(BENCH_DONE, BENCH_OK);
        return;
    }
    const uint32_t point = elapsedMs / BENCH_POINT_MS;
    const uint32_t phaseMs = elapsedMs % BENCH_POINT_MS;
    if (point > 0U && phaseMs == 0U) {
        if (stoppedMs < BENCH_SETTLE_MS) {
            benchStop(BENCH_ABORTED, BENCH_SETTLE);
            return;
        }
        const BenchPointStats previous = benchWheelCapture.points[point - 1U];
        if (!benchAdvanceVoltageOk(previous)) {
            benchStop(BENCH_ABORTED, BENCH_VOLTAGE_MARGIN);
            return;
        }
        const uint16_t peak = previous.peakLeftPulsePerMs > previous.peakRightPulsePerMs ?
            previous.peakLeftPulsePerMs : previous.peakRightPulsePerMs;
        uint16_t gain = BENCH_ADVANCE_MIN_GAIN;
        if (point > 1U) {
            const BenchPointStats earlier = benchWheelCapture.points[point - 2U];
            const uint16_t lastPeak = earlier.peakLeftPulsePerMs > earlier.peakRightPulsePerMs ?
                earlier.peakLeftPulsePerMs : earlier.peakRightPulsePerMs;
            if (peak > lastPeak && peak - lastPeak > gain) gain = peak - lastPeak;
        }
        if (peak >= BENCH_ADVANCE_PREV_PEAK || peak + gain >= BENCH_ADVANCE_PREDICTED_PEAK) {
            benchStop(BENCH_ABORTED, BENCH_SPEED_MARGIN);
            return;
        }
        stoppedMs = slowLeftMs = slowRightMs = 0U;
    }
#if ROBOTRACE_BENCH_WHEEL_CURRENT
    if (point == 0U) benchCurrentZero(phaseMs);
#endif
    const uint16_t requested = (uint16_t)(point * BENCH_COMMAND_STEP);
    benchWheelCapture.command = requested;
    if (!BMI088getAccele() || !isfinite(BMI088val.accele.z) || fabsf(BMI088val.accele.z) > 24.0f) {
        benchStop(BENCH_ABORTED, BENCH_IMU);
        return;
    }
    const uint16_t voltage_mV = (uint16_t)lroundf(batteryVoltage_V * 1000.0f);
    const uint16_t leftPulse = (uint16_t)(encCurrentL < 0 ? -(int32_t)encCurrentL : encCurrentL);
    const uint16_t rightPulse = (uint16_t)(encCurrentR < 0 ? -(int32_t)encCurrentR : encCurrentR);
    volatile BenchPointStats *const stats = &benchWheelCapture.points[point];
    if (leftPulse > stats->peakLeftPulsePerMs) stats->peakLeftPulsePerMs = leftPulse;
    if (rightPulse > stats->peakRightPulsePerMs) stats->peakRightPulsePerMs = rightPulse;
    if (voltage_mV < stats->minVoltage_mV) stats->minVoltage_mV = voltage_mV;
    if (voltage_mV > stats->maxVoltage_mV) stats->maxVoltage_mV = voltage_mV;
    int16_t command = 0;
    if (phaseMs >= BENCH_BASELINE_MS && phaseMs < BENCH_DRIVE_END_MS) {
        const uint32_t ramp = phaseMs - BENCH_BASELINE_MS;
        command = ramp < BENCH_RAMP_MS ? (int16_t)(ramp * requested / BENCH_RAMP_MS) : (int16_t)requested;
    }
    if (phaseMs >= BENCH_DRIVE_END_MS) {
        if (leftPulse == 0U && rightPulse == 0U) {
            if (stoppedMs < BENCH_SETTLE_MS) ++stoppedMs;
        } else {
            stoppedMs = 0U;
        }
    }
    const bool plateau = phaseMs >= BENCH_BASELINE_MS + BENCH_RAMP_MS && phaseMs < BENCH_DRIVE_END_MS;
    if (plateau && requested > 0U) {
        if (encCurrentL < BENCH_FORWARD_PULSE_MIN) ++slowLeftMs;
        else slowLeftMs = 0U;
        if (encCurrentR < BENCH_FORWARD_PULSE_MIN) ++slowRightMs;
        else slowRightMs = 0U;
        if (slowLeftMs >= BENCH_STALL_MS || slowRightMs >= BENCH_STALL_MS) {
            benchStop(BENCH_ABORTED, BENCH_NO_MOTION);
            return;
        }
    }
    motorCommandOut(command, command);
    if (plateau && phaseMs % BENCH_PERIOD_MS == 0U) {
        const uint32_t index = benchWheelCapture.count;
#if ROBOTRACE_BENCH_WHEEL_CURRENT
        uint16_t currentLeft, currentRight;
        const uint16_t currentFlags = benchReadCurrent(&currentLeft, &currentRight);
        const uint16_t reference_mV = (adcVref >= 2.5f && adcVref <= 3.6f) ?
            (uint16_t)lroundf(adcVref * 1000.0f) : 0U;
#endif
        benchWheelCapture.rows[index] = (BenchRow){
            (int16_t)lroundf(BMI088val.accele.z * 1000.0f),
            encCurrentL, encCurrentR, voltage_mV,
            (uint8_t)__HAL_TIM_GET_COMPARE(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_L),
            (uint8_t)__HAL_TIM_GET_COMPARE(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_R)
#if ROBOTRACE_BENCH_WHEEL_CURRENT
            , currentLeft, currentRight, reference_mV, currentFlags
#endif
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
#if ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000
        "Wait for >6-8.5 V", "Hold center 1 s", "Release to start",
#else
        "Wait for 7.5-8.5 V", "Hold center 1 s", "Release to start",
#endif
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
        if (state == BENCH_READY) ssd1306_printf(Font_6x8, "Auto: 0..%3lu", (unsigned long)benchWheelCapture.commandCeiling);
        else ssd1306_printf(Font_6x8, "Cmd %3lu", (unsigned long)command);
        ssd1306_UpdateScreen();
    }
    __WFI();
}
#endif
