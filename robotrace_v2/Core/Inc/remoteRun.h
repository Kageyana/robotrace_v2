#ifndef REMOTE_RUN_H_
#define REMOTE_RUN_H_
//====================================//
// インクルード
//====================================//
#include <stdbool.h>
#include <stdint.h>
#include "speedParameters.h"

//====================================//
// シンボル定義
//====================================//
#define REMOTE_RUN_MAGIC 0x4F545541U // "AUTO"
#define REMOTE_RUN_VERSION 3U // 3: ゲインの指示へ経路追従の横偏差・方位偏差ゲインを追加
#define REMOTE_RUN_GAIN_COUNT 22U // gainsの項目数。順序はremoteRun.cのgainFieldsを正とする
#define REMOTE_RUN_RECEIVER_WAIT_MS 15000U // 調整パラメータ: SD保存後、PCがログ受信を始めるまで待つ上限[ms]。
#define REMOTE_RUN_RECEIVER_LINK_MS 5000U // 調整パラメータ: 上記の待機を打ち切る生存信号の途切れ[ms]。
#define REMOTE_RUN_WHEEL_TOLERANCE_MM 2 // 調整パラメータ: 予告中に静止とみなす車輪の移動[mm]。
#define REMOTE_RUN_LINE_LIGHT_MS 500U // 調整パラメータ: 予告終了の何ms前からラインセンサーを点灯するか[ms]。
#define REMOTE_RUN_LINE_POSITION_MAX 2.5F // 調整パラメータ: 白線上とみなす中央からの偏差[センサー間隔]。
#define REMOTE_RUN_BATTERY_MIN_V 7.5F // 調整パラメータ: 開始を許可する電圧の下限[V]。
#define REMOTE_RUN_BATTERY_MAX_V 8.4F // 調整パラメータ: 開始を許可する電圧の上限[V]。

// PCからの指示。crcは token, opcode, arg0, arg1（SPEEDSではさらにspeeds、GAINSではgains）のCRC32。
typedef enum
{
	REMOTE_RUN_OP_OPEN = 1, // 1走分の受付を開始する
	REMOTE_RUN_OP_SPEEDS,   // speedsの48項目をこの走行だけに使う
	REMOTE_RUN_OP_PLAN,     // arg0: 走行モード番号(BOOST_*)、arg1: 下位16bitが一次ログ番号、上位16bitがSLIPの元にするDISTANCEログ番号（SLIP以外は0）
	REMOTE_RUN_OP_START,    // arg0: 1なら旋回校正から、0なら保存済み校正値で開始する
	REMOTE_RUN_OP_CLOSE,    // 開始せずに終える
	REMOTE_RUN_OP_GAINS     // gainsの22項目をこの走行だけに使う
} RemoteRunOpcode;

typedef enum
{
	REMOTE_RUN_STATE_IDLE = 0,
	REMOTE_RUN_STATE_OPEN,
	REMOTE_RUN_STATE_NOTICE,
	REMOTE_RUN_STATE_STARTING, // 旋回校正・カウントダウン
	REMOTE_RUN_STATE_RUNNING,
	REMOTE_RUN_STATE_STOPPING, // 減速・SD保存
	REMOTE_RUN_STATE_LOG_READY, // PCのログ受信開始待ち・送信中
	REMOTE_RUN_STATE_FINISHED, // 正常終了。発進待ちへ戻り、次の受付ができる
	REMOTE_RUN_STATE_CANCELLED // 理由はreason
} RemoteRunState;

typedef enum
{
	REMOTE_RUN_REASON_NONE = 0,
	REMOTE_RUN_REASON_LINK,        // 生存信号の途切れ
	REMOTE_RUN_REASON_SWITCH,      // 機体のスイッチ操作
	REMOTE_RUN_REASON_NOT_READY,   // 開始条件を満たさない
	REMOTE_RUN_REASON_NO_LINE,     // 白線上にない
	REMOTE_RUN_REASON_CALIBRATION, // 旋回校正の失敗
	REMOTE_RUN_REASON_START,       // 発進前の検査で中止
	REMOTE_RUN_REASON_STOPPED,     // 緊急停止またはログ保存失敗
	REMOTE_RUN_REASON_PC           // PCからの中止
} RemoteRunReason;

// 開始条件の不足を示すビット。0なら受付可能
#define REMOTE_RUN_LACK_DISPLAY 0x001U
#define REMOTE_RUN_LACK_SD 0x002U
#define REMOTE_RUN_LACK_IMU 0x004U
#define REMOTE_RUN_LACK_LINE_CALIBRATION 0x008U
#define REMOTE_RUN_LACK_BATTERY 0x010U
#define REMOTE_RUN_LACK_BUSY 0x020U
#define REMOTE_RUN_LACK_WINDOW 0x040U // 受付時間切れ、スイッチ操作後、または走行数の上限

// PCが書くのはtokenからcommandまでとspeeds・gains。gainsは受付前と適用後に、機体が現在値を公開する。
// commandは最後に、前回と異なる0以外の値を書く。
typedef struct
{
	uint32_t magic, version, bytes;
	uint32_t token, beat, stop, opcode, arg0, arg1, crc, command;
	uint32_t ack, result, state, reason, lack, windowLeftMs, millivolts;
	uint32_t logNumber, stopCode, runMs, maxGapMs;
	float speeds[TARGET_SPEED_PARAM_COUNT];
	int32_t gains[REMOTE_RUN_GAIN_COUNT];
} RemoteRunMailbox;

typedef enum
{
	REMOTE_RUN_START_NONE = 0,
	REMOTE_RUN_START_DIRECT,
	REMOTE_RUN_START_CALIBRATE
} RemoteRunStart;

//====================================//
// グローバル変数の宣言、定義
//====================================//
extern volatile RemoteRunMailbox remoteRunMailbox;

//====================================//
// プロトタイプ宣言
//====================================//
void remoteRunService(void);
void remoteRunPoll(void);
RemoteRunStart remoteRunTakeStart(void);
bool remoteRunHoldsStart(void);
bool remoteRunActive(void);
bool remoteRunAborting(void);
bool remoteRunCalibrated(void);
void remoteRunCancel(RemoteRunReason reason);
uint32_t remoteRunAwaitReceiver(uint16_t logNumber);
bool remoteRunFinish(void);

#endif // REMOTE_RUN_H_
