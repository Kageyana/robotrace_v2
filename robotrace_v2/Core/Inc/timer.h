#ifndef TIMER_H_
#define TIMER_H_

//====================================//
// インクルード
//====================================//
#include <stdint.h>
//====================================//
// 調整パラメータ
//====================================//
#define STRAIGHT_STATE_THRESHOLD_MM	70 // 直線状態へ移行するために必要な連続直線距離[mm]。
#define ISR_TIMING_IDLE_LOAD_MAX_US 600U // 計測ON版の静止試験専用CPU負荷の上限[us/1ms]。要求値0なら無効。

//====================================//
// グローバル変数の宣言、定義
//====================================//
extern float bootTime;
#if defined(ROBOTRACE_ISR_TIMING) && ROBOTRACE_ISR_TIMING
// モード番号0/予約1/2/3/4/5/6の順。廃止した番号1は記録せず、他の添字を維持する。
#define ISR_TIMING_MODE_COUNT 7U
typedef struct
{
	uint64_t totalCycles;
	uint32_t samples;
	uint32_t minCycles;
	uint32_t maxCycles;
	uint32_t over1ms;
} IsrTimingStats;
// 走行終了後、リセットせず静止状態でデバッガから読み出す。
extern volatile IsrTimingStats isrTimingStats[ISR_TIMING_MODE_COUNT];
// TIM6のUSER CODE入口からHAL処理後の読取まで。集計の末尾と例外入出は含めない。
extern volatile IsrTimingStats isrIrqTimingStats[ISR_TIMING_MODE_COUNT];
extern volatile uint32_t isrIrqPendingTicks[ISR_TIMING_MODE_COUNT];
// 停止・開始要求なしの計測専用。走行モード別の統計へ混ぜず、既定値0で無効。
extern volatile uint16_t isrTimingIdleLoadUs;
extern volatile IsrTimingStats isrIdleIrqTimingStats;
extern volatile uint32_t isrIdleIrqPendingTicks;
// エンコーダ読取の周期間隔が許容範囲から外れた記録だけを固定長で保持する。通常ビルドでは定義しない。
// 走行後はリセットせず静止状態でデバッガからisrEncoderIntervalEventsとisrEncoderIntervalEventCountを読み出す。
#define ISR_ENCODER_INTERVAL_EVENT_COUNT 64U // 保持する間隔異常の記録数[個]。古い記録は円環で上書きする。
#define ISR_ENCODER_INTERVAL_TOLERANCE_PERCENT 10U // 1ms周期に対して許容する間隔変動率[%]。
typedef struct {
	uint32_t tick, intervalCycles, readCycles, previousIrqCycles;
	int16_t pulseL, pulseR;
	uint16_t timerCount;
	uint8_t mode, previousIrqPending;
} IsrEncoderIntervalEvent;
extern volatile IsrEncoderIntervalEvent isrEncoderIntervalEvents[ISR_ENCODER_INTERVAL_EVENT_COUNT];
extern volatile uint32_t isrEncoderIntervalEventCount;
#endif
//====================================//
// プロトタイプ宣言
//====================================//
void Interrupt1ms(void);
void Interrupt500us(void);
void logWriteTask(void);
#if defined(ROBOTRACE_ISR_TIMING) && ROBOTRACE_ISR_TIMING
void timerTimingResetClock(void);
void timerTimingIrqBegin(void);
void timerTimingIrqEnd(void);
#endif

#endif // TIMER_H_
