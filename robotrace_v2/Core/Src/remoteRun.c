//====================================//
// インクルード
//====================================//
#include "main.h"
#include "remoteRun.h"
#include "remoteRunGate.h"
#include "analysisDisplay.h"
#include "logBinary.h"
#include "logTransfer.h"
#include "pathFollower.h"
#include <stddef.h>

//====================================//
// グローバル変数の宣言、定義
//====================================//
// 電源ONからPCだけで走行を開始する手放し運転。
volatile RemoteRunMailbox remoteRunMailbox = {
	.magic = REMOTE_RUN_MAGIC, .version = REMOTE_RUN_VERSION, .bytes = sizeof(RemoteRunMailbox)
};
static RemoteRunGate gate;
static speedParam savedParam;      // 受付前の速度設定。終了時に戻し、PCの値をSDや手動走行へ残さない
static int32_t savedGains[REMOTE_RUN_GAIN_COUNT]; // 受付前のゲイン。速度設定と同じく終了時に戻す
// PCと共有するゲインの順序。前半7項目がBASE、次の7項目がCURVE、次の6項目が全走行モード共通、最後の2項目が全経路モードの100倍値。
#define GAIN_PID(pid) &(pid).kp, &(pid).ki, &(pid).kd
#define GAIN_GROUP(group) GAIN_PID(controlGainProfiles[group].speed), GAIN_PID(controlGainProfiles[group].lineOmega), \
	&controlGainProfiles[group].speedFF
static int16_t *const gainFields[] = {
	GAIN_GROUP(CONTROL_GAIN_BASE), GAIN_GROUP(CONTROL_GAIN_CURVE), GAIN_PID(lineTraceCtrl), GAIN_PID(yawRateCtrl),
	(int16_t *)&shortcutSettings.kLateral_x100, (int16_t *)&shortcutSettings.kHeading_x100 // 上限はINT16_MAX以下
};
#undef GAIN_GROUP
#undef GAIN_PID
static RemoteRunStart pendingStart; // 予告を終え、setup_start()へ渡す開始方法
static bool calibrateFirst;        // 旋回校正から始めるか
static bool logReady;              // SD保存まで正常に終えたか
static uint32_t shownSeconds;      // 予告画面に表示済みの残り秒数
_Static_assert(offsetof(RemoteRunMailbox, token) == 12U, "PC command offset");
_Static_assert(offsetof(RemoteRunMailbox, ack) == 44U, "PC status offset");
_Static_assert(offsetof(RemoteRunMailbox, speeds) == 88U, "PC speed offset");
_Static_assert(offsetof(RemoteRunMailbox, gains) == 280U, "PC gain offset");
_Static_assert(sizeof(gainFields) / sizeof(gainFields[0]) == REMOTE_RUN_GAIN_COUNT, "PC gain count");
_Static_assert(PATH_KLATERAL_MAX_X100 <= INT16_MAX && PATH_KHEADING_MAX_X100 <= INT16_MAX, "path gain range");

//====================================//
// プロトタイプ宣言
//====================================//

/////////////////////////////////////////////////////////////////////
// モジュール名 lackingConditions
// 処理概要     手放し運転の開始に足りない条件を調べる
// 引数         now: 現在時刻[ms]
// 戻り値       REMOTE_RUN_LACK_*の組合せ。0は条件成立
/////////////////////////////////////////////////////////////////////
static uint32_t lackingConditions(uint32_t now)
{
	uint32_t lack = 0U;
	if (!modeDSP) lack |= REMOTE_RUN_LACK_DISPLAY;
	if (!initMSD || !insertSD() || !logRecoveryIsReady()) lack |= REMOTE_RUN_LACK_SD;
	if (!initIMU) lack |= REMOTE_RUN_LACK_IMU; // 発進待ちではIMUを休止するため、Initializedは条件にしない
	if (!isLineSensorCalibrationValid()) lack |= REMOTE_RUN_LACK_LINE_CALIBRATION;
	if (!batteryVoltageValid || batteryVoltage_V < REMOTE_RUN_BATTERY_MIN_V ||
		batteryVoltage_V > REMOTE_RUN_BATTERY_MAX_V) lack |= REMOTE_RUN_LACK_BATTERY;
	if (patternTrace != 0U || autoStart || emcStop || setupFlags.start || pattern.calibration != 1 ||
		testFlags.trace_test || testFlags.motor_test || calibratIMU || calibrateMotorCurrent) lack |= REMOTE_RUN_LACK_BUSY;
	// 受付後は、車輪に触れた時の短いクリック出力だけで中止しない。予告は最初から数え直す。
	if (gate.phase == REMOTE_RUN_PHASE_CLOSED && (motorpwmL || motorpwmR)) lack |= REMOTE_RUN_LACK_BUSY;
	if (remoteGateWindowLeft(&gate, now) == 0U) lack |= REMOTE_RUN_LACK_WINDOW;
	return lack;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 publishGains
// 処理概要     現在の設定用ゲインをPCへ公開する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void publishGains(void)
{
	for (uint32_t i = 0; i < REMOTE_RUN_GAIN_COUNT; i++) remoteRunMailbox.gains[i] = *gainFields[i];
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunRestore
// 処理概要     PCが変えた速度設定・ゲインと走行計画を破棄し、受付前の状態へ戻す
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void remoteRunRestore(void)
{
	tgtParam = savedParam;
	for (uint32_t i = 0; i < REMOTE_RUN_GAIN_COUNT; i++) *gainFields[i] = (int16_t)savedGains[i];
	optimalTrace = BOOST_NONE;
	numPPADarry = 0;
	pathFollowerInvalidateRoute();
	pendingStart = REMOTE_RUN_START_NONE;
	gate.phase = REMOTE_RUN_PHASE_CLOSED;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunCancel
// 処理概要     受付中の手放し運転を中止する。動き始めた後の中止では次の電源投入まで受け付けない
// 引数         reason: PCへ伝える中止理由
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void remoteRunCancel(RemoteRunReason reason)
{
	if (gate.phase == REMOTE_RUN_PHASE_CLOSED) return;
	if (gate.phase == REMOTE_RUN_PHASE_STARTED) gate.blocked = true;
	else powerLineSensors(0);
	remoteRunRestore();
	pattern.beforeHex = 255; // 発進待ち画面を描き直す
	remoteRunMailbox.reason = reason;
	remoteRunMailbox.state = REMOTE_RUN_STATE_CANCELLED;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 applySpeeds
// 処理概要     PCの48項目を検査し、全項目が有効な場合だけこの走行の速度設定にする
// 引数         speeds: 速度設定の写し
// 戻り値       1: 適用、負値: 範囲外だった項目番号-1
/////////////////////////////////////////////////////////////////////
static int32_t applySpeeds(const float *speeds)
{
	static const struct { float minimum, maximum; } limits[] = {
#define SPEED_PARAM_LIMIT(member, initial, label, step, minimum, maximum, unit, metadata) {minimum, maximum},
		SPEED_PARAM_FIELDS(SPEED_PARAM_LIMIT)
#undef SPEED_PARAM_LIMIT
	};
	for (int32_t i = 0; i < TARGET_SPEED_PARAM_COUNT; i++)
	{
		if (!isfinite(speeds[i]) || speeds[i] < limits[i].minimum || speeds[i] > limits[i].maximum) return -1 - i;
	}
	memcpy(&tgtParam, speeds, sizeof(tgtParam));
	optimalTrace = BOOST_NONE; // 以前の速度で作った計画を使わせない
	return 1;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 applyGains
// 処理概要     PCの22項目を検査し、全項目が有効な場合だけこの走行のPID・速度FF・経路追従ゲインにする
//              速度PIDとラインPIDの制御器へは、発進時にapplyControlGainGroup()が走行モードの組を反映する
// 引数         gains: ゲインの写し
// 戻り値       1: 適用、負値: 範囲外だった項目番号-1
/////////////////////////////////////////////////////////////////////
static int32_t applyGains(const int32_t *gains)
{
	for (uint32_t i = 0; i < REMOTE_RUN_GAIN_COUNT; i++)
	{
		const int16_t *field = gainFields[i];
		const bool lateral = field == (int16_t *)&shortcutSettings.kLateral_x100;
		const bool heading = field == (int16_t *)&shortcutSettings.kHeading_x100;
		// 比例ゲイン0では操舵または速度を制御できないため拒否する。
		const bool proportional = lateral || heading || field == &lineTraceCtrl.kp || field == &yawRateCtrl.kp ||
			field == &controlGainProfiles[CONTROL_GAIN_BASE].speed.kp || field == &controlGainProfiles[CONTROL_GAIN_CURVE].speed.kp ||
			field == &controlGainProfiles[CONTROL_GAIN_BASE].lineOmega.kp || field == &controlGainProfiles[CONTROL_GAIN_CURVE].lineOmega.kp;
		const int32_t maximum = lateral ? (int32_t)PATH_KLATERAL_MAX_X100 :
			heading ? (int32_t)PATH_KHEADING_MAX_X100 : PID_GAIN_MAX;
		if (gains[i] < (proportional ? 1 : PID_GAIN_MIN) || gains[i] > maximum) return -1 - (int32_t)i;
	}
	for (uint32_t i = 0; i < REMOTE_RUN_GAIN_COUNT; i++) *gainFields[i] = (int16_t)gains[i];
	publishGains();
	return 1;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 buildPlan
// 処理概要     SDの一次ログを解析し、現在の速度設定で走行計画を作る
// 引数         mode: 走行モード番号、source: 元ログ番号。下位16bitが一次、上位16bitがSLIPで反映するDISTANCE
// 戻り値       正: 計画の点数（一次走行は1）、0以下: 解析エラー
/////////////////////////////////////////////////////////////////////
static int32_t buildPlan(uint32_t mode, uint32_t source)
{
	const uint32_t logNumber = source & UINT16_MAX;
	const uint32_t slipLogNumber = source >> 16; // 0はSLIPを使わない計画
	optimalTrace = BOOST_NONE;
	if (mode == BOOST_NONE) return 1;
	if (logNumber == 0U || logNumber > INT16_MAX || slipLogNumber > INT16_MAX ||
		(slipLogNumber != 0U && mode != BOOST_DISTANCE)) return -100;
	int32_t result = -101;
	analysisDisplayBegin("BLE AUTO", (int16_t)logNumber);
	switch (mode)
	{
	case BOOST_DISTANCE:
		// SLIPは自動5走と同じく、一次の距離計画へ直前のDISTANCEの滑りを反映する。
		result = slipLogNumber == 0U ? readLogDistance((int)logNumber) :
			readLogDistanceSlip((int16_t)logNumber, (int16_t)slipLogNumber, NULL);
		break;
	case BOOST_PATH_REPLAY: result = routeBuildFromLog((int)logNumber, 0U); break;
	case BOOST_SHORTCUT: result = routeBuildFromLog((int)logNumber, shortcutSettings.maxLevel); break;
	case BOOST_PATH_CURVE: result = routeBuildCurvatureFromLog((int)logNumber); break;
	case BOOST_SHORTCUT_CURVE:
		result = routeBuildShortcutCurvatureFromLog((int)logNumber, shortcutSettings.maxLevel);
		break;
	default: break;
	}
	ssd1306_FillRectangle(0, 15, 127, 63, Black);
	ssd1306_SetCursor(20, 25);
	ssd1306_printf(Font_11x18, result > 0 ? "BLE AUTO" : "Plan NG");
	analysisDisplayEnd();
	if (result > 0) optimalIndex = 0U;
	else optimalTrace = BOOST_NONE;
	return result;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 handleCommand
// 処理概要     PCの指示を1件だけ処理し、結果を公開する
// 引数         lack: 不足している開始条件、now: 現在時刻[ms]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void handleCommand(uint32_t lack, uint32_t now)
{
	const uint32_t command = remoteRunMailbox.command;
	if (command == 0U || command == remoteRunMailbox.ack) return;
	__DMB(); // commandより先に書かれた引数を読む
	const uint32_t fields[4] = {remoteRunMailbox.token, remoteRunMailbox.opcode,
		remoteRunMailbox.arg0, remoteRunMailbox.arg1};
	float speeds[TARGET_SPEED_PARAM_COUNT];
	for (uint32_t i = 0; i < TARGET_SPEED_PARAM_COUNT; i++) speeds[i] = remoteRunMailbox.speeds[i];
	int32_t gains[REMOTE_RUN_GAIN_COUNT];
	for (uint32_t i = 0; i < REMOTE_RUN_GAIN_COUNT; i++) gains[i] = remoteRunMailbox.gains[i];
	uint32_t crc = logBinaryCrcUpdate(UINT32_MAX, (const uint8_t *)fields, sizeof(fields));
	if (fields[1] == REMOTE_RUN_OP_SPEEDS) crc = logBinaryCrcUpdate(crc, (const uint8_t *)speeds, sizeof(speeds));
	if (fields[1] == REMOTE_RUN_OP_GAINS) crc = logBinaryCrcUpdate(crc, (const uint8_t *)gains, sizeof(gains));

	int32_t result = 0; // 0は順序・識別子・CRCの不一致による拒否
	if (~crc == remoteRunMailbox.crc)
	{
		if (fields[1] == REMOTE_RUN_OP_OPEN)
		{
			if (remoteGateOpen(&gate, fields[0], lack == 0U, now))
			{
				savedParam = tgtParam;
				for (uint32_t i = 0; i < REMOTE_RUN_GAIN_COUNT; i++) savedGains[i] = *gainFields[i];
				pendingStart = REMOTE_RUN_START_NONE;
				calibrateFirst = logReady = false;
				remoteRunMailbox.logNumber = remoteRunMailbox.stopCode = remoteRunMailbox.runMs = 0U;
				remoteRunMailbox.reason = REMOTE_RUN_REASON_NONE;
				remoteRunMailbox.state = REMOTE_RUN_STATE_OPEN;
				logTransferMailbox.hostSession = 0U; // 切断済みの旧受信者を、走行後の受信者と取り違えない
				pattern.display = HEX_START; // 手で置いた際の車輪操作で画面が切り替わっていても戻す
				pattern.beforeHex = 255;
				encClick = 0;
				result = 1;
			}
		}
		else if (gate.phase == REMOTE_RUN_PHASE_OPEN && fields[0] == gate.token)
		{
			switch (fields[1])
			{
			case REMOTE_RUN_OP_SPEEDS: result = applySpeeds(speeds); break;
			case REMOTE_RUN_OP_GAINS: result = applyGains(gains); break;
			case REMOTE_RUN_OP_PLAN: result = buildPlan(fields[2], fields[3]); break;
			case REMOTE_RUN_OP_START:
				if (remoteGateNoticeBegin(&gate, encTotalL, encTotalR, now))
				{
					calibrateFirst = fields[2] != 0U;
					shownSeconds = 0U;
					remoteRunMailbox.state = REMOTE_RUN_STATE_NOTICE;
					result = 1;
				}
				break;
			case REMOTE_RUN_OP_CLOSE:
				remoteRunCancel(REMOTE_RUN_REASON_PC);
				result = 1;
				break;
			default: break;
			}
		}
	}
	remoteRunMailbox.result = (uint32_t)result;
	__DMB();
	remoteRunMailbox.ack = command;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 noticeStep
// 処理概要     発進予告を表示し、終了時に白線上なら開始要求を作る
// 引数         now: 現在時刻[ms]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void noticeStep(uint32_t now)
{
	const uint32_t left = remoteGateNoticeLeft(&gate, encTotalL, encTotalR,
		encMM(REMOTE_RUN_WHEEL_TOLERANCE_MM), now);
	const uint32_t seconds = (left + 999U) / 1000U;
	if (seconds != shownSeconds && seconds > 0U)
	{
		shownSeconds = seconds;
		ssd1306_FillRectangle(0, 15, 127, 63, Black);
		ssd1306_SetCursor(20, 18);
		ssd1306_printf(Font_11x18, "BLE AUTO");
		ssd1306_SetCursor(8, 42);
		ssd1306_printf(Font_7x10, "Start in %lu s", (unsigned long)seconds);
	}
	powerLineSensors(left <= REMOTE_RUN_LINE_LIGHT_MS ? 1U : 0U);
	if (left > 0U) return;

	float position = 0.0F;
	const bool onLine = setupLinePosition(&position) && fabsf(position) <= REMOTE_RUN_LINE_POSITION_MAX;
	powerLineSensors(0);
	if (!onLine)
	{
		remoteRunCancel(REMOTE_RUN_REASON_NO_LINE);
		return;
	}
	gate.phase = REMOTE_RUN_PHASE_STARTED;
	gate.runs++;
	gate.maxGapMs = 0U; // 停止中の経路解析による間隔を、走行中の通信品質に混ぜない
	pendingStart = calibrateFirst ? REMOTE_RUN_START_CALIBRATE : REMOTE_RUN_START_DIRECT;
	remoteRunMailbox.state = REMOTE_RUN_STATE_STARTING;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunService
// 処理概要     メインループごとに生存信号とスイッチを取り込み、走行段階を公開する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void remoteRunService(void)
{
	// 走行中はスイッチの取得が止まるため、発進前だけ使う。
	const bool switchOn = patternTrace <= 10U && (swValTact != SW_NONE || swValMainTact != SW_NONE);
	remoteGateSample(&gate, remoteRunMailbox.beat, switchOn, HAL_GetTick());
	remoteRunMailbox.maxGapMs = gate.maxGapMs;
	if (gate.phase != REMOTE_RUN_PHASE_STARTED || logReady) return;
	remoteRunMailbox.state = patternTrace <= 10U ? REMOTE_RUN_STATE_STARTING :
		patternTrace < 100U ? REMOTE_RUN_STATE_RUNNING : REMOTE_RUN_STATE_STOPPING;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunPoll
// 処理概要     発進待ち・設定画面でPCの指示と発進予告を処理する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void remoteRunPoll(void)
{
	if (gate.phase == REMOTE_RUN_PHASE_STARTED)
	{
		encClick = 0;
		// 開始要求を渡した後に発進待ちへ戻っていれば、発進前の検査で中止されている。
		if (pendingStart == REMOTE_RUN_START_NONE && pattern.calibration == 1 && !setupFlags.start)
			remoteRunCancel(REMOTE_RUN_REASON_START);
		return;
	}
	const uint32_t now = HAL_GetTick();
	const uint32_t lack = lackingConditions(now);
	remoteRunMailbox.lack = lack;
	remoteRunMailbox.windowLeftMs = remoteGateWindowLeft(&gate, now);
	remoteRunMailbox.millivolts = batteryVoltageValid ? (uint32_t)(batteryVoltage_V * 1000.0F) : 0U;

	if (gate.phase == REMOTE_RUN_PHASE_CLOSED) publishGains();
	else
	{
		encClick = 0; // 受付中は車輪で画面を切り替えない
		if (gate.pressed) remoteRunCancel(REMOTE_RUN_REASON_SWITCH);
		else if (remoteRunMailbox.stop == gate.token) remoteRunCancel(REMOTE_RUN_REASON_PC);
		else if (remoteGateLinkLost(&gate, REMOTE_RUN_LINK_IDLE_MS, now)) remoteRunCancel(REMOTE_RUN_REASON_LINK);
		else if (lack != 0U) remoteRunCancel(REMOTE_RUN_REASON_NOT_READY);
	}
	handleCommand(lack, now);
	if (gate.phase == REMOTE_RUN_PHASE_NOTICE) noticeStep(HAL_GetTick());
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunTakeStart
// 処理概要     予告を終えた開始要求を1回だけ渡す
// 引数         なし
// 戻り値       開始方法。要求なしはREMOTE_RUN_START_NONE
/////////////////////////////////////////////////////////////////////
RemoteRunStart remoteRunTakeStart(void)
{
	const RemoteRunStart start = pendingStart;
	pendingStart = REMOTE_RUN_START_NONE;
	return start;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunHoldsStart
// 処理概要     手動・自動の開始スイッチを無視するか判定する。中止に使った押下で発進させない
// 引数         なし
// 戻り値       true: 無視する
/////////////////////////////////////////////////////////////////////
bool remoteRunHoldsStart(void)
{
	static bool held;
	if (gate.phase != REMOTE_RUN_PHASE_CLOSED) held = true;
	else if (swValTact == SW_NONE && swValMainTact == SW_NONE) held = false;
	return held;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunActive
// 処理概要     PCの要求で動き始めた走行を処理中か判定する
// 引数         なし
// 戻り値       true: 旋回校正からログ送信までの間
/////////////////////////////////////////////////////////////////////
bool remoteRunActive(void)
{
	return gate.phase == REMOTE_RUN_PHASE_STARTED;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunAborting
// 処理概要     動作中の手放し運転を停止すべきか判定する
// 引数         なし
// 戻り値       true: 通信の途切れ、PCの停止要求、または発進前のスイッチ操作
/////////////////////////////////////////////////////////////////////
bool remoteRunAborting(void)
{
	return gate.phase == REMOTE_RUN_PHASE_STARTED && (remoteRunMailbox.stop == gate.token || gate.pressed ||
		remoteGateLinkLost(&gate, REMOTE_RUN_LINK_MOTION_MS, HAL_GetTick()));
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunCalibrated
// 処理概要     この走行の前に旋回校正を行ったか判定する
// 引数         なし
// 戻り値       true: 校正値をSDへ保存する
/////////////////////////////////////////////////////////////////////
bool remoteRunCalibrated(void)
{
	return gate.phase == REMOTE_RUN_PHASE_STARTED && calibrateFirst;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunAwaitReceiver
// 処理概要     SD保存後、PCが生存信号からログ受信へ切り替えるまで停止したまま待つ。ISRから呼ばない
// 引数         logNumber: 保存したログ番号
// 戻り値       受信者の識別子。0は手放し運転でない、または受信者なし
/////////////////////////////////////////////////////////////////////
uint32_t remoteRunAwaitReceiver(uint16_t logNumber)
{
	if (gate.phase != REMOTE_RUN_PHASE_STARTED) return 0U;
	logReady = true;
	remoteRunMailbox.logNumber = logNumber;
	remoteRunMailbox.stopCode = emcStop;
	remoteRunMailbox.runMs = goalTime;
	__DMB();
	remoteRunMailbox.state = REMOTE_RUN_STATE_LOG_READY;
	const uint32_t begin = HAL_GetTick();
	for (;;)
	{
		const uint32_t session = logTransferMailbox.hostSession;
		if (session != 0U) return session;
		const uint32_t now = HAL_GetTick();
		remoteGateSample(&gate, remoteRunMailbox.beat, false, now);
		if ((uint32_t)(now - begin) >= REMOTE_RUN_RECEIVER_WAIT_MS ||
			remoteGateLinkLost(&gate, REMOTE_RUN_RECEIVER_LINK_MS, now)) return 0U;
		HAL_Delay(1U);
	}
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteRunFinish
// 処理概要     停止・ログ処理を終えた走行を閉じる。正常終了だけ次の受付を開く
// 引数         なし
// 戻り値       true: 正常終了。発進待ちへ戻してよい
/////////////////////////////////////////////////////////////////////
bool remoteRunFinish(void)
{
	if (gate.phase != REMOTE_RUN_PHASE_STARTED) return false;
	if (!logReady || emcStop != 0U)
	{
		remoteRunMailbox.stopCode = emcStop;
		remoteRunCancel(REMOTE_RUN_REASON_STOPPED);
		return false;
	}
	remoteRunRestore();
	gate.windowStart = HAL_GetTick();
	remoteRunMailbox.state = REMOTE_RUN_STATE_FINISHED;
	return true;
}
