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
#define ROBOTRACE_BENCH_WHEEL_COMMAND 200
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
static bool modeDSP = true, imuOk = true, batteryVoltageValid = true;
static uint8_t swValTact, swValMainTact;
static int16_t encCurrentL, encCurrentR, applied;
static float batteryVoltage_V = 8;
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
static void updateBatteryVoltage(void) {}
static void getEncoder(void) {}
static void setEncoderVal(void) {}
static void getSwitches(void) {}
static bool BMI088getAccele(void) { return imuOk; }
static void ssd1306_Fill(int value) { (void)value; }
static void ssd1306_SetCursor(int x, int y) { (void)x; (void)y; }
static void ssd1306_printf(int font, const char *fmt, ...) { (void)font; (void)fmt; }
static void ssd1306_UpdateScreen(void) {}
#endif
"""
CHECK = r"""
#include <assert.h>
#include <string.h>
#include "benchWheel.c"
static void ticks(unsigned n) { while (n--) { ++wallTick; benchWheelTick(); } }
static void reset(void) {
    benchWheelCapture = (BenchCapture){0};
    benchFreezeAtInit = benchFreezeAtAbort = 0;
    benchEnabled = watchdogStarted = false;
    elapsedMs = releasedMs = heldMs = 0;
    captureStartTick = wallTick = 0; selectionReleased = false;
    modeDSP = imuOk = batteryVoltageValid = true;
    batteryVoltage_V = 8;
    swValTact = swValMainTact = 0;
    encCurrentL = encCurrentR = 0;
    mockDebug.APB1FZ = DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    driveTicks = maxApplied = 0;
    benchWheelInit();
    assert(mockDebug.APB1FZ == 0 && mockWatchdog.RLR == 4095);
    assert(benchFreezeAtInit == DBGMCU_APB1_FZ_DBG_IWDG_STOP && benchFreezeAtAbort == 0);
}
static void arm(void) {
    swValTact = SW_PUSH;
    ticks(1000); assert(benchWheelCapture.state == BENCH_ARMED && applied == 0);
    ticks(100); assert(benchWheelCapture.state == BENCH_ARMED && applied == 0);
    swValTact = 0; ticks(1);
    assert(benchWheelCapture.state == BENCH_ACTIVE && applied == 0);
}
static void start(void) {
    ticks(350);
    assert(benchWheelCapture.state == BENCH_READY && benchWheelCapture.command == 0);
    swValTact = SW_UP; ticks(30);
    assert(benchWheelCapture.command == 100 && applied == 0);
    swValTact = SW_NONE; ticks(1);
    swValTact = SW_UP; ticks(30);
    assert(benchWheelCapture.command == 200 && applied == 0);
    swValTact = SW_NONE; ticks(1);
    swValTact = SW_UP; ticks(30);
    assert(benchWheelCapture.command == 200 && applied == 0);
    swValTact = SW_NONE; ticks(1);
    arm();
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
    swValTact = 0; start();
    ticks(500); assert(benchWheelCapture.count == 100 && applied == 0);
    ticks(1); assert(applied == 0);
    ticks(5349); assert(applied == 200);
    ticks(1); assert(applied == 0);
    ticks(500); assert(benchWheelCapture.state == BENCH_DONE);
    assert(benchWheelCapture.count == 1270 && driveTicks < 5350 && maxApplied == 200);
    assert(benchWheelCapture.timerCounts == 75 && benchWheelCapture.rows[170].leftCompare == 10);
    assert(benchWheelCapture.rows[170].rightCompare == 8 && benchWheelCapture.rows[1170].leftCompare == 0);
    ticks(10000); assert(benchWheelCapture.count == 1270 && applied == 0);
    reset(); start(); ticks(1000); swValTact = SW_PUSH; assert_abort(BENCH_BUTTON);
    reset(); start(); ticks(1000); batteryVoltage_V = 7.3f; assert_abort(BENCH_VOLTAGE);
    reset(); start(); ticks(1000); encCurrentR = -321; assert_abort(BENCH_SPEED);
    reset(); start(); ticks(1000); imuOk = false; assert_abort(BENCH_IMU);
    reset(); start(); ticks(1000); mockDebug.APB1FZ = DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    assert_abort(BENCH_IWDG_FREEZE);
    assert(benchFreezeAtAbort == DBGMCU_APB1_FZ_DBG_IWDG_STOP);
    reset(); start(); ticks(1000); wallTick += 100; assert_abort(BENCH_DEADLINE);
    reset(); ticks(350); arm(); ticks(6351);
    assert(benchWheelCapture.state == BENCH_DONE && benchWheelCapture.count == 1270 && driveTicks == 0);
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("zig", help="path to Zig with native C compilation")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        workspace = Path(directory)
        (workspace / "mock.h").write_text(STUB, encoding="utf-8")
        for header in ("benchWheel", "main", "control", "encoder", "battery",
                       "BMI088", "motor", "switch"):
            (workspace / f"{header}.h").write_text('#include "mock.h"\n', encoding="utf-8")
        (workspace / SOURCE.name).write_bytes(SOURCE.read_bytes())
        test = workspace / "test.c"
        test.write_text(CHECK, encoding="utf-8")
        exe = workspace / "test.exe"
        subprocess.run([args.zig, "cc", "-std=c11", "-Werror", "-Wall", str(test),
                        "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
    print("Bench firmware simulated: arm, stop, abort, guard and no automatic restart PASS")


if __name__ == "__main__":
    main()
