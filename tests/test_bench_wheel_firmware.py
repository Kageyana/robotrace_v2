"""Host-side state-machine check for benchWheel.c using simulated peripherals."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "robotrace_v2" / "Core" / "Src" / "benchWheel.c"
STUB = r"""
#ifndef MOCK_H
#define MOCK_H
#include <stdbool.h>
#include <stdint.h>
#define ROBOTRACE_BENCH_WHEEL 1
#ifndef ROBOTRACE_BENCH_WHEEL_COMMAND
#define ROBOTRACE_BENCH_WHEEL_COMMAND 200
#endif
#define DBGMCU_APB1_FZ_DBG_IWDG_STOP (1u << 12)
#define SW_NONE 0
#define SW_PUSH 2
#define SW_UP 1
#define SW_DOWN 5
#define MOTOR_PERIOD 74U
#define MOTOR_TIM_CH_L 2
#define MOTOR_TIM_CH_R 3
#define __HAL_TIM_GET_COMPARE(handle, ch) ((ch) == 2 ? applied / 20 : applied / 25)
#define PULSE_METER 91458
#define Font_6x8 0
#define Black 0
#define __DMB() ((void)0)
#define __WFI() ((void)0)
static struct { uint32_t APB1FZ; } mockDebug;
static struct { uint32_t KR, PR, RLR, SR; } mockWatchdog;
#define DBGMCU (&mockDebug)
#define IWDG (&mockWatchdog)
static bool modeDSP = true, imuOk = true, batteryVoltageValid = true, simulateWheels = true;
static uint8_t swValTact, swValMainTact;
static uint16_t swValTactAD;
static int stickAdOverride;
static int16_t encCurrentL, encCurrentR, applied;
static float batteryVoltage_V = 8;
static float rawBatteryVoltage;
static uint32_t adcSequence;
static bool adcPublishes;
#if ROBOTRACE_BENCH_WHEEL_CURRENT
static uint16_t lineSensorVrefSample;
static float adcVref = 3.3f;
static uint16_t mockCurrentFlags;
static uint32_t Motor_ReadBenchCurrentWindow(uint16_t *left, uint16_t *right, uint16_t *flags) {
    *left = (uint16_t)(2040 * 16 + applied);
    *right = (uint16_t)(2050 * 16 - applied);
    *flags = mockCurrentFlags;
    return adcSequence;
}
#endif
#define BATTERY_VOLTAGE_MIN_VALID_V 5.0f
#define BATTERY_VOLTAGE_MAX_VALID_V 8.8f
#define BATTERY_VOLTAGE_LPF_COEF 0.18126925f
#define AD2VOLTAGE(ad) ((float)(ad) / 1000.0f)
static struct { struct { float z; } accele; } BMI088val = {{1.0f}};
static unsigned driveTicks, maxApplied;
static uint32_t wallTick;
static void motorCommandOut(int16_t l, int16_t r) {
    (void)r; applied = l;
    if (l > 0) { ++driveTicks; if ((unsigned)l > maxApplied) maxApplied = l; }
}
static void setADC2Standby(bool value) { (void)value; }
static bool setSetupIMUActive(bool value) { return value && imuOk; }
static uint32_t HAL_GetTick(void) { return wallTick; }
static void getVref(void) {}
static uint32_t Control_GetBenchBatteryFrame(uint16_t *rawAd) {
    *rawAd = (uint16_t)(rawBatteryVoltage * 1000.0f + 0.5f);
    return adcSequence;
}
static void getEncoder(void) { if (simulateWheels) encCurrentL = encCurrentR = applied / 4; }
static void setEncoderVal(void) {}
static void getSwitches(void) {
    swValTactAD = (uint16_t)(stickAdOverride >= 0 ? stickAdOverride :
                 swValTact == SW_NONE ? 4091 : swValTact == SW_PUSH ? 55 : 2180);
}
static bool BMI088getAccele(void) { return imuOk; }
static void ssd1306_Fill(int value) { (void)value; }
static void ssd1306_SetCursor(int x, int y) { (void)x; (void)y; }
static void ssd1306_printf(int font, const char *fmt, ...) { (void)font; (void)fmt; }
static void ssd1306_UpdateScreen(void) {}
#endif
"""
CHECK = r"""
#include <assert.h>
#include "benchWheel.c"
static void ticks(unsigned n) {
    while (n--) {
        ++wallTick;
        if (adcPublishes) ++adcSequence;
        benchWheelTick();
    }
}
static void tickTo(uint32_t t) { assert(t >= elapsedMs); ticks(t - elapsedMs); }
static void reset(void) {
    benchWheelCapture = (BenchCapture){0};
    benchFreezeAtInit = benchFreezeAtAbort = 0;
    benchEnabled = watchdogStarted = false;
    elapsedMs = releasedMs = heldMs = stoppedMs = slowLeftMs = slowRightMs = 0;
    armReleaseMs = armDirectionMs = armWaitMs = 0;
    benchButtonAbortState = benchButtonAbortKeys = benchButtonAbortAdc = benchButtonAbortElapsedMs = 0;
    stickAdOverride = -1;
    captureStartTick = wallTick = 0;
    modeDSP = imuOk = batteryVoltageValid = simulateWheels = true;
    batteryVoltage_V = rawBatteryVoltage = 8;
    benchBatterySequence = benchBatterySeenMs = benchBatteryFault = adcSequence = 0;
    benchBatterySeen = benchBatteryRawOk = false;
    adcPublishes = true;
#if ROBOTRACE_BENCH_WHEEL_CURRENT
    currentLastWindow = currentZeroSumL = currentZeroSumR = 0;
    lineSensorVrefSample = 1500;
    mockCurrentFlags = 3;
#endif
    swValTact = swValMainTact = 0;
    encCurrentL = encCurrentR = 0;
    mockDebug.APB1FZ = DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    driveTicks = maxApplied = 0;
    benchWheelInit();
    assert(mockDebug.APB1FZ == 0 && mockWatchdog.RLR == 4095);
    assert(benchFreezeAtInit == DBGMCU_APB1_FZ_DBG_IWDG_STOP && benchFreezeAtAbort == 0);
}
static void start(void) {
    ticks(350);
    assert(benchWheelCapture.state == BENCH_READY && benchWheelCapture.command == 0);
    swValTact = SW_UP; ticks(30);
    assert(benchWheelCapture.command == 0 && applied == 0);
    swValTact = SW_PUSH; ticks(1000);
    assert(benchWheelCapture.state == BENCH_ARMED && applied == 0);
    ticks(100); assert(benchWheelCapture.state == BENCH_ARMED && applied == 0);
    swValTact = SW_NONE; ticks(BENCH_ARM_RELEASE_MS - 1U);
    assert(benchWheelCapture.state == BENCH_ARMED && applied == 0);
    ticks(1); assert(benchWheelCapture.state == BENCH_ACTIVE && applied == 0);
}
static void assert_abort(uint32_t reason) {
    ticks(1); assert(benchWheelCapture.state == BENCH_ABORTED);
    assert(benchWheelCapture.reason == reason && applied == 0);
    ticks(8000); assert(benchWheelCapture.state == BENCH_ABORTED && applied == 0);
}
int main(void) {
    reset();
    swValTact = SW_PUSH; ticks(2000);
    assert(benchWheelCapture.state == BENCH_WAIT && applied == 0);
    swValTact = SW_NONE; start();
    tickTo(850); assert(benchWheelCapture.count == 0 && applied == 0);
    tickTo(BENCH_POINT_MS); assert(benchWheelCapture.count == 1000 && driveTicks == 0);
    tickTo(BENCH_POINT_MS + 851); assert(benchWheelCapture.count == 1001 && applied == 100);
    assert(benchWheelCapture.rows[1000].leftCompare == 5 && benchWheelCapture.rows[1000].rightCompare == 4);
    tickTo(BENCH_END_MS); ticks(1);
    assert(benchWheelCapture.state == BENCH_DONE && applied == 0);
    assert(benchWheelCapture.count == BENCH_ROWS && maxApplied == ROBOTRACE_BENCH_WHEEL_COMMAND);
#if ROBOTRACE_BENCH_WHEEL_CURRENT
    assert(benchWheelCapture.magic == 0x34425652U && sizeof(BenchRow) == 18);
    assert(benchWheelCapture.currentZeroCountL == 400 && benchWheelCapture.currentZeroCountR == 400);
    assert(benchWheelCapture.currentZeroLeftQ4 == 2040 * 16 && benchWheelCapture.currentZeroRightQ4 == 2050 * 16);
    assert(benchWheelCapture.rows[1000].currentLeftQ4 > benchWheelCapture.currentZeroLeftQ4);
    assert(benchWheelCapture.rows[1000].currentRightQ4 < benchWheelCapture.currentZeroRightQ4);
    assert(benchWheelCapture.rows[1000].currentFlags == 7 && benchWheelCapture.rows[1000].currentVref_mV == 3300);
#endif
    assert(benchWheelCapture.points[BENCH_POINT_COUNT - 1].peakLeftPulsePerMs ==
           ROBOTRACE_BENCH_WHEEL_COMMAND / 4);
    ticks(10000); assert(benchWheelCapture.state == BENCH_DONE && applied == 0);

#if ROBOTRACE_BENCH_WHEEL_CURRENT
    reset(); start(); mockCurrentFlags = 1; tickTo(BENCH_BASELINE_MS + BENCH_RAMP_MS + 1);
    assert(benchWheelCapture.currentZeroCountL == 400 && benchWheelCapture.currentZeroCountR == 0);
    assert(benchWheelCapture.currentZeroRightQ4 == UINT16_MAX && benchWheelCapture.rows[0].currentFlags == 5);
    mockCurrentFlags = 3;
    uint16_t left, right;
    assert(benchReadCurrent(&left, &right) == 4); // same sequence: raw retained, neither valid
#endif
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); swValTact = SW_PUSH; assert_abort(BENCH_BUTTON);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); assert(applied == 100);
#if ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000
    rawBatteryVoltage = 6.001f; ticks(1);
    assert(benchWheelCapture.state == BENCH_ACTIVE && applied == 100);
    rawBatteryVoltage = 6.0f; assert_abort(BENCH_VOLTAGE);
    assert(benchBatteryFault == BENCH_ADC_OK && batteryVoltage_V > 6.0f);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000);
    batteryVoltage_V = 5.999f; rawBatteryVoltage = 6.001f;
    assert_abort(BENCH_VOLTAGE); assert(benchBatteryFault == BENCH_ADC_OK);
    reset(); rawBatteryVoltage = 6.0f; ticks(400);
    assert(benchWheelCapture.state == BENCH_WAIT && applied == 0);
#else
    batteryVoltage_V = rawBatteryVoltage = 7.5f; ticks(1);
    assert(benchWheelCapture.state == BENCH_ACTIVE && applied == 100);
    batteryVoltage_V = rawBatteryVoltage = 7.3f;
    assert_abort(BENCH_VOLTAGE); assert(benchBatteryFault == BENCH_ADC_OK);
#endif
    reset(); start(); tickTo(BENCH_POINT_MS + 1000);
    batteryVoltage_V = rawBatteryVoltage = 8.51f;
    assert_abort(BENCH_VOLTAGE); assert(benchBatteryFault == BENCH_ADC_OK);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); assert(applied == 100);
    rawBatteryVoltage = 4.9f; assert_abort(BENCH_VOLTAGE);
    assert(benchBatteryFault == BENCH_ADC_INVALID && !batteryVoltageValid);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); assert(applied == 100);
    rawBatteryVoltage = 8.9f; assert_abort(BENCH_VOLTAGE);
    assert(benchBatteryFault == BENCH_ADC_INVALID);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); assert(applied == 100);
    adcPublishes = false; ticks(BENCH_ADC_MAX_AGE_MS - 1U);
    assert(benchWheelCapture.state == BENCH_ACTIVE && applied == 100);
    assert_abort(BENCH_VOLTAGE); assert(benchBatteryFault == BENCH_ADC_STALE);
    reset(); adcPublishes = false; ticks(400);
    assert(benchWheelCapture.state == BENCH_WAIT && applied == 0);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); simulateWheels = false;
    assert(BENCH_SPEED_LIMIT_PULSE_MS == (ROBOTRACE_BENCH_WHEEL_SPEED_MM_S == 3500 ? 320 : 411));
    encCurrentR = -BENCH_SPEED_LIMIT_PULSE_MS;
    ticks(1); assert(benchWheelCapture.state == BENCH_ACTIVE && applied == 100);
    encCurrentR = -(BENCH_SPEED_LIMIT_PULSE_MS + 1);
    assert_abort(BENCH_SPEED);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); imuOk = false; assert_abort(BENCH_IMU);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); mockDebug.APB1FZ = DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    assert_abort(BENCH_IWDG_FREEZE);
    assert(benchFreezeAtAbort == DBGMCU_APB1_FZ_DBG_IWDG_STOP);
    reset(); start(); tickTo(BENCH_POINT_MS + 1000); wallTick += 100; assert_abort(BENCH_DEADLINE);

    reset(); start(); tickTo(BENCH_POINT_MS + BENCH_DRIVE_END_MS + 1);
    simulateWheels = false; encCurrentL = encCurrentR = 5;
    tickTo(2U * BENCH_POINT_MS); assert_abort(BENCH_SETTLE);
    assert(maxApplied == 100);

    reset(); start(); batteryVoltage_V = rawBatteryVoltage = 7.6f; ticks(3);
    batteryVoltage_V = rawBatteryVoltage = 8;
    tickTo(BENCH_POINT_MS);
#if ROBOTRACE_BENCH_WHEEL_MIN_MV == 6000
    ticks(1); assert(benchWheelCapture.state == BENCH_ACTIVE && benchWheelCapture.command == 100);
    const uint16_t blocked[] = {5999U, 6000U};
    const uint16_t allowed = 6001U;
#else
    assert_abort(BENCH_VOLTAGE_MARGIN); assert(maxApplied == 0);
    const uint16_t blocked[] = {7649U};
    const uint16_t allowed = 7650U;
#endif
    for (unsigned i = 0; i < sizeof(blocked) / sizeof(blocked[0]); ++i) {
        reset(); start(); tickTo(BENCH_POINT_MS);
        benchWheelCapture.points[0].minVoltage_mV = blocked[i];
        assert_abort(BENCH_VOLTAGE_MARGIN); assert(maxApplied == 0);
    }
    reset(); start(); tickTo(BENCH_POINT_MS);
    benchWheelCapture.points[0].minVoltage_mV = allowed;
    benchWheelCapture.points[0].maxVoltage_mV = 8350U;
    ticks(1); assert(benchWheelCapture.state == BENCH_ACTIVE &&
                     benchWheelCapture.command == 100 && applied == 0);
    reset(); start(); tickTo(BENCH_POINT_MS);
    benchWheelCapture.points[0].maxVoltage_mV = 8351U;
    assert_abort(BENCH_VOLTAGE_MARGIN); assert(maxApplied == 0);
    reset(); start(); tickTo(BENCH_POINT_MS);
    benchWheelCapture.points[0] = (BenchPointStats){0, 0, UINT16_MAX, 0};
    assert_abort(BENCH_VOLTAGE_MARGIN); assert(maxApplied == 0);

    reset(); start(); tickTo(BENCH_POINT_MS + 1000);
    simulateWheels = false; encCurrentL = encCurrentR = BENCH_ADVANCE_PREV_PEAK;
    ticks(2); simulateWheels = true;
    tickTo(2U * BENCH_POINT_MS); assert_abort(BENCH_SPEED_MARGIN);
    assert(maxApplied == 100);

    reset(); start(); simulateWheels = false;
    tickTo(BENCH_POINT_MS + BENCH_BASELINE_MS + BENCH_RAMP_MS + BENCH_STALL_MS - 1);
    assert_abort(BENCH_NO_MOTION);
    assert(maxApplied == 100);

    reset(); ticks(350); swValTact = SW_PUSH; ticks(1000);
    assert(benchWheelCapture.state == BENCH_ARMED && applied == 0);
    swValTact = SW_NONE; stickAdOverride = 3450; ticks(100);
    assert(benchWheelCapture.state == BENCH_ARMED && armReleaseMs == 0 && applied == 0);
    stickAdOverride = -1; ticks(BENCH_ARM_RELEASE_MS - 1U);
    swValTact = SW_PUSH; ticks(5);
    swValTact = SW_UP; ticks(12);
    swValTact = SW_NONE; ticks(BENCH_ARM_RELEASE_MS - 1U);
    assert(benchWheelCapture.state == BENCH_ARMED && applied == 0);
    ticks(1); assert(benchWheelCapture.state == BENCH_ACTIVE && applied == 0);
    swValMainTact = 6; assert_abort(BENCH_BUTTON);
    assert(benchButtonAbortState == BENCH_ACTIVE && benchButtonAbortKeys == 0x600U &&
           benchButtonAbortAdc == 4091 && benchButtonAbortElapsedMs == 0);

    reset(); ticks(350); swValTact = SW_PUSH; ticks(1000);
    swValMainTact = 7; assert_abort(BENCH_BUTTON);
    assert(benchButtonAbortState == BENCH_ARMED && benchButtonAbortKeys == 0x702U && benchButtonAbortAdc == 55);

    reset(); ticks(350); swValTact = SW_PUSH; ticks(1000); swValTact = SW_UP;
    ticks(BENCH_ARM_CANCEL_MS - 1U); assert(benchWheelCapture.state == BENCH_ARMED);
    assert_abort(BENCH_BUTTON);
    assert(benchButtonAbortState == BENCH_ARMED && benchButtonAbortKeys == SW_UP);

    reset(); ticks(350); swValTact = SW_PUSH; ticks(1000);
    ticks(BENCH_ARM_TIMEOUT_MS - 1U); assert(benchWheelCapture.state == BENCH_ARMED);
    assert_abort(BENCH_RELEASE_TIMEOUT);
    return 0;
}
"""


def read_c_function(source, signature):
    start = source.index(signature)
    opening = source.index("{", start)
    depth = 1
    for end in range(opening + 1, len(source)):
        depth += (source[end] == "{") - (source[end] == "}")
        if not depth:
            return source[start:end + 1]
    raise ValueError(f"unclosed function {signature}")


def check_current_ring(zig, workspace):
    source = (SOURCE.parent / "motor.c").read_text(encoding="utf-8")
    pieces = [read_c_function(source, signature) for signature in (
        "static bool benchCurrentClipped", "void getMotorAD(", "uint32_t Motor_ReadBenchCurrentWindow")]
    ring = workspace / "current-ring.c"
    ring.write_text(r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#define MOTOR_AD_WINDOW 32U
#define ROBOTRACE_BENCH_WHEEL_CURRENT 1
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
static uint32_t cntMotorAD, motorCurrentADLSum, motorCurrentADRSum;
static uint16_t motorCurrentADLInt[32], motorCurrentADRInt[32];
static uint8_t benchCurrentClipsL, benchCurrentClipsR;
""" + "\n".join(pieces) + r"""
int main(void) {
    uint16_t left, right, flags;
    assert(Motor_ReadBenchCurrentWindow(&left, &right, &flags) == 0U);
    assert(left == UINT16_MAX && right == UINT16_MAX && flags == 0);
    for (unsigned i = 0; i < 31; ++i) getMotorAD(2048, 2050);
    assert(Motor_ReadBenchCurrentWindow(&left, &right, &flags) == 31U && flags == 0);
    getMotorAD(2048, 2050);
    assert(Motor_ReadBenchCurrentWindow(&left, &right, &flags) == 32U && flags == 3);
    assert(left == 2048 * 16 && right == 2050 * 16);
    getMotorAD(4095, 2050);
    Motor_ReadBenchCurrentWindow(&left, &right, &flags);
    assert(flags == 2 && left == (31 * 2048 + 4095 + 1) / 2 && right == 2050 * 16);
    for (unsigned i = 0; i < 31; ++i) getMotorAD(2048, 2050);
    Motor_ReadBenchCurrentWindow(&left, &right, &flags); assert(flags == 2);
    getMotorAD(2048, 2050);
    Motor_ReadBenchCurrentWindow(&left, &right, &flags); assert(flags == 3);
    getMotorAD(2048, 0);
    Motor_ReadBenchCurrentWindow(&left, &right, &flags); assert(flags == 1);
}
""", encoding="utf-8")
    exe = workspace / "current-ring.exe"
    subprocess.run([zig, "cc", "-std=c11", "-Werror", "-Wall", str(ring), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    print("Bench current: actual DMA-ring code startup, clipping, recovery and Q4 scaling PASS")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("zig", help="path to Zig with native C compilation")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        workspace = Path(directory)
        (workspace / "mock.h").write_text(STUB, encoding="utf-8")
        for header in ("benchWheel", "main", "control", "encoder", "battery",
                       "BMI088", "motor", "switch", "lineSensor"):
            (workspace / f"{header}.h").write_text('#include "mock.h"\n', encoding="utf-8")
        (workspace / SOURCE.name).write_bytes(SOURCE.read_bytes())
        test = workspace / "test.c"
        test.write_text(CHECK, encoding="utf-8")
        check_current_ring(args.zig, workspace)
        profiles = [(cap, speed, voltage, 0) for cap in (200, 1000)
                    for speed in (3500, 4500) for voltage in (7500, 6000)]
        profiles.append((400, 4500, 6000, 1))
        for cap, speed, voltage, log_current in profiles:
            exe = workspace / f"test-{cap}-{speed}-{voltage}-{log_current}.exe"
            subprocess.run([args.zig, "cc", "-std=c11", "-Werror", "-Wall",
                            f"-DROBOTRACE_BENCH_WHEEL_COMMAND={cap}",
                            f"-DROBOTRACE_BENCH_WHEEL_SPEED_MM_S={speed}",
                            f"-DROBOTRACE_BENCH_WHEEL_MIN_MV={voltage}",
                            f"-DROBOTRACE_BENCH_WHEEL_CURRENT={log_current}", str(test),
                            "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)
            print(f"Bench cap={cap}, speed={speed} mm/s, low voltage={voltage} mV, current={log_current}: PASS")


if __name__ == "__main__":
    main()
