//====================================//
// インクルード
//====================================//
#include "control.h"
#include "main.h"
#include "analysisDisplay.h"
#include "slipDetection.h"
#include "autoRun.h"
#include "pathFollower.h"
#include "BMI088.h"
#include "PIDcontrol.h"
#include "encoder.h"
#include "motor.h"
#include "logTransfer.h"
#include "remoteRun.h"
#include "courseReturn.h"
#include "fatfs.h"
#include "battery.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

//====================================//
// グローバル変数の宣言、定義
//====================================//
// モード関連
uint8_t patternTrace = 0;
bool modeDSP = false;		// ディスプレイ表示可否	false:消灯		true:表示
bool modeLOG = false;		// ログ取得状況			false:ログ停止	true:ログ取得中
bool initMSD = false;		// microSD初期化状況	false:初期化失敗	true:初期化成功
bool initLCD = false;		// LCD初期化状況		false:初期化失敗	true:初期化成功
bool initIMU = false;		// IMU初期化状況		false:初期化失敗	true:初期化成功
bool initCurrent = false;	// 電流センサ初期化状況	false:初期化失敗	true:初期化成功
static bool softreset = false;		// ソフトウェアリセット	false:リセット未実行	true:リセット実行
static bool normalStopHolding = false; // 通常ゴールの速度0検出後の停止制御保持中
static uint32_t normalStopHoldTick = 0U; // 通常ゴールで停止保持を始めた時刻[ms]
static float goalStopStartSpeed_mps = 0.0F; // ゴール確認時の平均エンコーダ速度[m/s]。減速傾斜の起点
static uint32_t goalStopStartTick = 0U; // ゴール確認時刻[ms]。減速傾斜の起点
uint8_t autoStart = 0;				// 5走を自動で開始する
int16_t autoStartAnalyze = 0; 		// 自動走行で使用するログの解析番号

static AutoRunPlan autoRunCurrentPlan = {0U, AUTO_RUN_MODE_INVALID, 0, 0, AUTO_RUN_SPEED_SET_SCREEN};
static AutoRunConfigLoadResult autoRunConfigLoadResult = AUTO_RUN_CONFIG_LOAD_IO_ERROR;
bool stateCrossLine = false;		// クロスライン検出状態
float rocrun = 2000;		// 曲率半径計算用変数
LineGainLog lineGainLog;
static bool lineGainChanged = false;
static int16_t beforeGainP = 0, beforeGainD = 0;
static bool lineCurveGainHold = false;

uint16_t analogValLSon[NUM_SENSORS+1]; // ADC結果格納配列
uint16_t analogValLSoff[NUM_SENSORS+1]; // ADC結果格納配列s
uint16_t analogVal2[4];			  // ADC結果格納配列
static volatile uint32_t adc2FrameSequence; // DMA完了後、4入力の値を反映してから進める
static bool adc2StandbyActive;
static bool adc2StandbyUnavailable;

// 速度パラメータ関連
speedParam tgtParam = {
#define SPEED_PARAM_DEFAULT(member, initial, label, step, minimum, maximum, unit, metadata) initial,
    SPEED_PARAM_FIELDS(SPEED_PARAM_DEFAULT)
#undef SPEED_PARAM_DEFAULT
};
// 経路追従へ渡す1msの生エンコーダ増分。未検証の滑り距離補正は行わない。
static int32_t encCurrentCorr_p = 0;
#define PATTERN_COURSE_RETURN 110U // コースアウト後の帰還。100超なので1ms処理は速度PIDとラインPIDを更新する。
static CourseReturnPhase shownReturnPhase = COURSE_RETURN_IDLE; // 画面へ表示済みの帰還段階
//====================================//
// プロトタイプ宣言
//====================================//

static const char *getRunStartBlockReason(void);
static bool isRunStartAllowed(void);
static void showRunStartBlocked(const char *reason);
static bool blockRunStartIfNeeded(void);
static void resetToStandby(void);
static void resetForNextAutoRun(void);
/////////////////////////////////////////////////////////////////////
// モジュール名 restartADC2
// 処理概要     ADC2の取得方式を切り替え、待機時は1組、連続取得時は電流平均窓分のDMA完了を待つ
// 引数         standby: trueなら1msに1組、falseなら連続取得
// 戻り値       true: 新しい値を反映済み、false: 再開失敗または時間切れ
/////////////////////////////////////////////////////////////////////
static bool restartADC2(bool standby)
{
	// DMAの準備中に外部トリガが入らないよう、TIM3の更新出力を先に外す。
	MODIFY_REG(htim3.Instance->CR2, TIM_CR2_MMS, TIM_TRGO_RESET);
	setLineSensorTimerStandby(standby);
	if (HAL_ADC_Stop_DMA(&hadc2) != HAL_OK) return false;

	hadc2.Init.ContinuousConvMode = standby ? DISABLE : ENABLE;
	hadc2.Init.ExternalTrigConv = standby ? ADC_EXTERNALTRIGCONV_T3_TRGO : ADC_SOFTWARE_START;
	hadc2.Init.ExternalTrigConvEdge = standby ? ADC_EXTERNALTRIGCONVEDGE_RISING : ADC_EXTERNALTRIGCONVEDGE_NONE;
	// 共通ADCクロックやADC1の設定を保ち、停止中のADC2だけを書き換える。
	MODIFY_REG(hadc2.Instance->CR2, ADC_CR2_CONT | ADC_CR2_EXTSEL | ADC_CR2_EXTEN,
		standby ? ADC_EXTERNALTRIGCONV_T3_TRGO | ADC_EXTERNALTRIGCONVEDGE_RISING : ADC_CR2_CONT);
	const uint32_t firstFrame = adc2FrameSequence;
	if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)analogVal2, 4U) != HAL_OK) return false;
	if (standby)
	{
		// 全4入力が揃う時だけ通知する。連続取得への復帰時はHALが半転送割り込みも戻す。
		__HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT);
		MODIFY_REG(htim3.Instance->CR2, TIM_CR2_MMS, TIM_TRGO_UPDATE);
	}

	const uint32_t startTick = HAL_GetTick();
	const uint32_t frameCount = standby ? 1U : MOTOR_AD_WINDOW;
	while (adc2FrameSequence - firstFrame < frameCount)
	{
		if (HAL_GetTick() - startTick >= ADC2_MODE_TIMEOUT_MS) return false;
		if (standby) __WFI();
	}
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 setADC2Standby
// 処理概要     ADC2を切り替え、待機方式に異常があれば連続取得へ戻す
// 引数         standby: trueなら1ms周期の取得、falseなら連続取得
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void setADC2Standby(bool standby)
{
	if (adc2StandbyActive == standby || (standby && adc2StandbyUnavailable)) return;
	if (restartADC2(standby))
	{
		adc2StandbyActive = standby;
		return;
	}
	if (!standby || !restartADC2(false)) Error_Handler();
	adc2StandbyUnavailable = true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 setSetupIMUActive
// 処理概要     セットアップ中のIMU要求に応じて休止・復帰し、切替異常を開始禁止に反映する
// 引数         active: trueで取得開始、falseで休止
// 戻り値       true: 正常、false: 初期化または切替失敗
/////////////////////////////////////////////////////////////////////
bool setSetupIMUActive(bool active)
{
	if (!initIMU || (BMI088val.Initialized != 0U) == active) return initIMU;
	initIMU = BMI088setActive(active);
	if (!active) clearIMUval(); // 休止をまたいで積分値や前回のジャイロ値を引き継がない。
	return initIMU;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 updateDisplayDmaAndWait
// 処理概要     初期化表示をDMA更新し、完了しない場合はタイムアウトで抜ける
// 引数         timeout_ms: 待ち時間上限[ms]
// 戻り値       true: 更新完了 false: タイムアウト
/////////////////////////////////////////////////////////////////////
static bool updateDisplayDmaAndWait(uint32_t timeout_ms)
{
	uint32_t startTick = HAL_GetTick();

	if (!modeDSP)
	{
		return true;
	}

	ssd1306_UpdateScreen_DMA();
	while (!ssd1306_IsTransferCompleted())
	{
		if ((HAL_GetTick() - startTick) >= timeout_ms)
		{
			ssd1306_StopDMA();
			SSD1306_DMA_Completed = 1;
			return false;
		}
	}

	return true;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 showSlipAnalysisProgress
// 処理概要     SLIP解析の段階と読込行数を画面に表示する
// 引数         stage: 解析段階、lineNo: 読み込んだ行数
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void showSlipAnalysisProgress(const char *stage, uint32_t lineNo)
{
	analysisDisplayProgress(stage, lineNo);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 showRunLogStatus
// 処理概要     走行結果の下にSD保存状態とBLE送信状態を表示する
// 引数         sdStatus: SD保存状態、bleStatus: BLE送信状態。NULLなら空欄
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void showRunLogStatus(const char *sdStatus, const char *bleStatus)
{
	// 6ピクセル幅の文字21個で、前の状態の文字まで上書きする。
	ssd1306_SetCursor(0, 48);
	ssd1306_printf(Font_6x8, "%-21s", sdStatus);
	ssd1306_SetCursor(0, 56);
	ssd1306_printf(Font_6x8, "%-21s", bleStatus ? bleStatus : "");
}
/////////////////////////////////////////////////////////////////////
// モジュール名 showCourseReturnStatus
// 処理概要     緊急停止理由の行へ帰還の段階または開始しない理由を表示する
// 引数         label: 見出し、detail: 段階名または理由
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void showCourseReturnStatus(const char *label, const char *detail)
{
	char text[19];
	snprintf(text, sizeof(text), "%s %s", label, detail);
	// 7ピクセル幅の文字18個で、停止理由と前の段階の文字まで上書きする。
	ssd1306_SetCursor(0, 35);
	ssd1306_printf(Font_7x10, "%-18s", text);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 showRunLogTransfer
// 処理概要     SD保存完了と転送中または最終結果を併記する
// 引数         state: BLEログ送信状態
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void showRunLogTransfer(LogTransferState state)
{
	if (__get_IPSR() != 0U) return;
	const char *const labels[] = {
		[LOG_TRANSFER_SENDING] = "BLE Sending",
		[LOG_TRANSFER_SENT] = "BLE Sent",
		[LOG_TRANSFER_NO_RECEIVER] = "BLE No receiver",
		[LOG_TRANSFER_FAILED] = "BLE Failed",
		[LOG_TRANSFER_SKIPPED] = "BLE Skipped",
	};
	showRunLogStatus("SD Saved", labels[state]);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 saveRunLog
// 処理概要     走行ログを確定し、画面がある場合は保存と転送の状態を表示する
// 引数         なし
// 戻り値       true: SD保存完了、false: SD保存失敗
/////////////////////////////////////////////////////////////////////
static bool saveRunLog(void)
{
	if (modeDSP)
	{
		showRunLogStatus("SD Writing", NULL);
		logTransferSetStatusCallback(showRunLogTransfer);
	}
	bool saved = endLog();
	if (modeDSP)
	{
		logTransferSetStatusCallback(NULL);
		if (!saved)
		{
			showRunLogStatus(logOverflow || markerOverflow ? "SD Buffer overflow" : "SD Write failed", "BLE Skipped");
		}
	}
	return saved;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 finishBinaryLogStorage
// 処理概要     停止出力を保ち、endLogで確定したbinの保存状態を確認する
// 引数         なし
// 戻り値       true: 保存可能 false: 保存・初期確認失敗
/////////////////////////////////////////////////////////////////////
static bool finishBinaryLogStorage(void)
{
    motorCommandOut(0, 0);
    return logRecoveryIsReady();
}

/////////////////////////////////////////////////////////////////////
// モジュール名 stopMotorHoldComplete
// 処理概要     速度0を初めて検出してから停止制御を保持する時間を判定する
// 引数         holding: 速度0検出済みの状態、startTick: 初回検出時刻[ms]
// 戻り値       true: 保持時間が経過した、false: 停止待ちまたは保持中
/////////////////////////////////////////////////////////////////////
static bool stopMotorHoldComplete(bool *holding, uint32_t *startTick)
{
	uint32_t now = HAL_GetTick();
	if (!*holding && encCurrentN == 0)
	{
		*holding = true;
		*startTick = now;
	}
	// 保持中に再び動いても、目標速度0のPIDを継続して停止へ戻す。
	return *holding && (uint32_t)(now - *startTick) >= RUN_STOP_HOLD_MS;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 goalStopBegin
// 処理概要     ゴール後停止の減速傾斜・停止保持の状態を初期化する
// 引数         startSpeed_mps: ゴール確認時の平均エンコーダ速度[m/s]、now: 現在時刻[ms]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void goalStopBegin(float startSpeed_mps, uint32_t now)
{
	goalStopStartSpeed_mps = (isfinite(startSpeed_mps) && startSpeed_mps > 0.0F) ? startSpeed_mps : 0.0F;
	goalStopStartTick = now;
	normalStopHolding = false;
	normalStopHoldTick = 0U;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 goalStopTargetSpeed
// 処理概要     ゴール後の速度目標を、減速傾斜と停止指令の大きい方にする。1パルス/ms未満は0にそろえる
// 引数         commandSpeed_mps: 停止指令速度[m/s]（ゴール後50mm未満はstop、以後0）、now: 現在時刻[ms]
// 戻り値       速度目標[m/s]（0、または1パルス/ms以上）
/////////////////////////////////////////////////////////////////////
static float goalStopTargetSpeed(float commandSpeed_mps, uint32_t now)
{
	const float elapsed_s = (float)(uint32_t)(now - goalStopStartTick) * 0.001F;
	float rampSpeed_mps = goalStopStartSpeed_mps - (GOAL_STOP_DECEL_MPS2 * elapsed_s);
	if (!(rampSpeed_mps > 0.0F)) rampSpeed_mps = 0.0F;
	if (!(commandSpeed_mps > 0.0F)) commandSpeed_mps = 0.0F;
	const float target_mps = (commandSpeed_mps > rampSpeed_mps) ? commandSpeed_mps : rampSpeed_mps;
	// 速度PIDは整数のpulse/ms目標が変わった時だけ小数m/s指令からFFを再計算する。
	// 1パルス未満の正の指令で0パルスへ変わると、前進側の転がり抵抗FFが残り続けるため0にそろえる。
	return (target_mps * PULSE_MILLIMETER < 1.0F) ? 0.0F : target_mps;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 goalStopHoldComplete
// 処理概要     速度目標0の到達後に初めて速度0を検出したら停止保持を始め、保持時間の経過を判定する
// 引数         targetZero: 速度目標が0に達した、now: 現在時刻[ms]
// 戻り値       true: 保持時間が経過した、false: 停止待ちまたは保持中
/////////////////////////////////////////////////////////////////////
static bool goalStopHoldComplete(bool targetZero, uint32_t now)
{
	if (!normalStopHolding)
	{
		// 減速傾斜の途中（目標>0）の車輪ロックによる速度0では保持へ入らない。
		if (targetZero && encCurrentN == 0)
		{
			normalStopHolding = true;
			normalStopHoldTick = now;
		}
	}
	// 保持中に再び動いても、目標速度0のPIDを継続して停止へ戻す。
	return normalStopHolding && (uint32_t)(now - normalStopHoldTick) >= RUN_STOP_HOLD_MS;
}

// タイマ関連
uint32_t cntRun = 0;
int16_t countdown;

// マーカー関連
uint8_t courseMarker;
uint8_t beforeCourseMarker;
uint16_t cntMarker = 0;
uint8_t courseMarkerLog = 0;

// ログ関連
uint32_t goalTime = 0;

///////////////////////////////////////////////////////////////////////////
// モジュール名 systemInit
// 処理概要     初期化処理
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void initSystem(void)
{
	pathFollowerInvalidateRoute();
	HAL_StatusTypeDef resultHAL[12] = {};
	bool statusGPIO = true;
	int16_t cntFiles = 0;

	// GPIO初期化 ソフトリセット中の場合は実行しない
	if(!softreset)
	{
		// 制御計算中もLED位相とADC完了を処理できるよう、タイマー開始前に設定する。
		HAL_NVIC_SetPriority(TIM6_DAC_IRQn, CONTROL_IRQ_PREEMPT_PRIORITY, 0U);
		// ADC
		// ADC2のDMAは16ビット転送。HALにはバッファのアドレスを渡す。
		resultHAL[1] = HAL_ADC_Start_DMA(&hadc2, (uint32_t *)analogVal2, 4U);

		// Encoder count
		resultHAL[2] = HAL_TIM_Encoder_Start(&ENC_TIM_HANDLER_R, TIM_CHANNEL_ALL);
		resultHAL[3] = HAL_TIM_Encoder_Start(&ENC_TIM_HANDLER_L, TIM_CHANNEL_ALL);

		// Motor driver
		resultHAL[4] = HAL_TIM_PWM_Start(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_L);
		resultHAL[5] = HAL_TIM_PWM_Start(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_R);
		resultHAL[6] = HAL_TIM_PWM_Start(&MOTOR_TIM_HANDLER, MOTOR_SUCTION_TIM_CH);

		__HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_L, 0);
		__HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLER, MOTOR_TIM_CH_R, 0);
		__HAL_TIM_SET_COMPARE(&MOTOR_TIM_HANDLER, MOTOR_SUCTION_TIM_CH, 0);
		// line sensor PWM
		resultHAL[7] = HAL_TIM_Base_Start_IT(&htim3);
		resultHAL[8] = HAL_TIM_PWM_Start_IT(&htim3, TIM_CHANNEL_3);
		resultHAL[9] = HAL_TIM_OC_Start_IT(&htim3, TIM_CHANNEL_1);
	}
	motorCommandOut(0, 0);
	MotorFanPwmOut(0);
	powerLineSensors(0);
	powerMarkerSensors(0);

	// ADC2のDMAで電圧・スイッチ等の最初の取得を待つ。
	HAL_Delay(100);

	// Extended board
	if (swValTactAD > 2000) // 5方向タクトスイッチのプルアップを検出したら拡張ボードを接続している
	{
		// Display
		modeDSP = true;
		ssd1306_Init();
		ssd1306_Fill(Black);
		// トップバー表示

		SchmittBatery(); // バッテリレベルを取得
		showBatMark();	 // 電池マーク
		showBattery();	 // 充電Lv表示
		ssd1306_SetCursor(0, 16);
		ssd1306_printf(Font_6x8, "Exboard connect");
		updateDisplayDmaAndWait(DISPLAY_INIT_DMA_TIMEOUT_MS); // グラフィック液晶更新

		setLED(0, 0, 50, 0); // 初期化 成功 緑点灯
	}
	else
	{
		modeDSP = false;
		setLED(0, 50, 0, 0); // 初期化 失敗 赤点灯
	}
	sendLED();

	// microSD
	courseReturnSetEnabled(COURSE_RETURN_ENABLED_DEFAULT);
	autoRunState.configReady = false;
	autoRunConfigLoadResult = AUTO_RUN_CONFIG_LOAD_IO_ERROR;
	ssd1306_SetCursor(0, 28);
	if (insertSD())
	{
		if(!softreset || !initMSD)
		{
			initMSD = initMicroSD();
		}

		if(initMSD || softreset)
		{
			(void)logPrepareBinaryStorage(); // binのヘッダと保存状態だけを確認し、CSV化しない
			cntFiles = getFileNumbers();	// 走行ログのファイル番号を取得
			getLogNumber();		// 前回の解析ログナンバーを取得

			// 前回のPIDゲインを取得
			readPIDparameters(&lineTraceCtrl);
			readControlGainProfiles(); // 既存3ファイルから走行モード別の2組を取得
			readPIDparameters(&yawRateCtrl);

			readLinesenval(); // ラインセンサの最大値と最小値を取得
			readTgtspeeds();  // 目標速度を取得
			readShortcutSettings(); // 経路追従・ショートカット設定を取得
			autoRunConfigLoadResult = readAutoRunSettings(); // オートスタート2～5走目の方式を取得
			readImuTempCompensation(); // BMI088ジャイロZ温度係数を取得
			if (initMSD) courseReturnSetEnabled(readCourseReturnSetting());

			if (modeDSP)
			{
				if (!logRecoveryIsReady()) ssd1306_printf(Font_6x8, "SD BIN invalid");
				else if (logHasIncompleteTemp()) ssd1306_printf(Font_6x8, "SD TMP kept");
				else ssd1306_printf(Font_6x8, "MicroSD success");
			}
			setLED(1, 0, 50, 0); // 初期化 成功 緑点灯
		}
	}
	else
	{
		if (modeDSP)
		{
			ssd1306_printf(Font_6x8, "MicroSD failed");
		}
		setLED(1, 50, 0, 0); // 初期化 失敗 赤点灯
	}
	if (modeDSP)
	{
		updateDisplayDmaAndWait(DISPLAY_INIT_DMA_TIMEOUT_MS); // 全ページ送信完了まで待つ
	}
	sendLED();

	// SD読込の有無に関係なく、走行用左右PIDへ確定した速度ゲインを反映する。
	applyControlGainGroup(CONTROL_GAIN_BASE);

	// IMU
	initIMU = initBMI088();
	ssd1306_SetCursor(0, 40);
	if (initIMU)
	{
		if (modeDSP)
		{
			ssd1306_printf(Font_6x8, "IMU     success");
		}
		setLED(2, 0, 50, 0); // 初期化 成功 緑点灯
	}
	else
	{
		if (modeDSP)
		{
			ssd1306_printf(Font_6x8, "IMU     failed");
		}
		setLED(2, 50, 0, 0); // 初期化 失敗 赤点灯
	}
	if (modeDSP)
	{
		updateDisplayDmaAndWait(DISPLAY_INIT_DMA_TIMEOUT_MS); // 全ページ送信完了まで待つ
	}
	sendLED();

	//HAL各機能スタート時のエラーチェック
	if(!softreset)
	{
		// Timer interrupt
		resultHAL[10] = HAL_TIM_Base_Start_IT(&htim6);
		resultHAL[11] = HAL_TIM_Base_Start_IT(&htim7);

		uint8_t j = 0;
		for (uint8_t i = 0; i < 10; i++)
		{
			j += resultHAL[i];
			if (j > 0)
			{
				statusGPIO = false;
			}
		}
		if (statusGPIO)
		{
			setLED(3, 0, 50, 0); // 初期化 成功 緑点灯
			if (modeDSP)
			{
				ssd1306_printf(Font_6x8, "GPIO    success");
			}
		}
		else
		{
			setLED(3, 50, 0, 0); // 初期化 失敗 赤点灯
			if (modeDSP)
			{
				ssd1306_printf(Font_6x8, "GPIO    failed");
			}
			Error_Handler();
		}
		if (modeDSP)
		{
			updateDisplayDmaAndWait(DISPLAY_INIT_DMA_TIMEOUT_MS); // 全ページ送信完了まで待つ
		}
		sendLED();
	}
	
	HAL_Delay(1000);

	// Sd card未挿入の警告
	if (!insertSD())
	{
		if (modeDSP)
		{
			ssd1306_FillRectangle(0, 15, 127, 63, Black); // メイン表示空白埋め
			ssd1306_SetCursor(15, 30);
			ssd1306_printf(Font_11x18, "No SDcard");
			updateDisplayDmaAndWait(DISPLAY_INIT_DMA_TIMEOUT_MS); // 全ページ送信完了まで待つ

			HAL_Delay(1000);
		}
	}
	else
	{
		if(cntFiles > FILENUMBER_ALARM)
		{
			ssd1306_FillRectangle(0, 15, 127, 63, Black); // メイン表示空白埋め
			ssd1306_SetCursor(20, 16);
			ssd1306_printf(Font_11x18, "Too many");
			ssd1306_SetCursor(14, 36	);
			ssd1306_printf(Font_11x18, "Log files");
			updateDisplayDmaAndWait(DISPLAY_INIT_DMA_TIMEOUT_MS); // 全ページ送信完了まで待つ

			HAL_Delay(1000);
		}
	}

	clearLED();
	// DWT初期化
	initCycleCounter();
	resetCycleCounter();
	enableCycleCounter(); // カウント開始
#if defined(ROBOTRACE_ISR_TIMING) && ROBOTRACE_ISR_TIMING
	timerTimingResetClock();
#endif

	updateBatteryVoltage(); // バッテリ電圧を計算

	encClick = 0; // ホイールクリッククリア
}

///////////////////////////////////////////////////////////////////////////
// モジュール名 getRunStartBlockReason
// 処理概要     走行開始を禁止する理由を取得する
// 引数         なし
// 戻り値       NULL:走行開始可能, 文字列:走行開始禁止理由
///////////////////////////////////////////////////////////////////////////
static const char *getRunStartBlockReason(void)
{
	if (!isSupportedRunMode(optimalTrace)) return "MODE invalid";
	if (insertSD() && !logRecoveryIsReady()) return "BIN storage failed";
	if (!initIMU || !BMI088val.Initialized)
	{
		return "IMU failed";
	}
	if (!isLineSensorCalibrationValid())
	{
		return "LS calib";
	}
	return NULL;
}

///////////////////////////////////////////////////////////////////////////
// モジュール名 isRunStartAllowed
// 処理概要     現在の初期化状態で走行開始してよいか判定する
// 引数         なし
// 戻り値       true:走行開始可能 false:走行開始禁止
///////////////////////////////////////////////////////////////////////////
static bool isRunStartAllowed(void)
{
	return getRunStartBlockReason() == NULL;
}

///////////////////////////////////////////////////////////////////////////
// モジュール名 showRunStartBlocked
// 処理概要     走行開始禁止理由をディスプレイに表示する
// 引数         reason:走行開始禁止理由
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
static void showRunStartBlocked(const char *reason)
{
	if (!modeDSP)
	{
		return;
	}

	ssd1306_FillRectangle(0, 15, 127, 63, Black);
	ssd1306_SetCursor(15, 25);
	ssd1306_printf(Font_11x18, "Start NG");
	ssd1306_SetCursor(20, 50);
	ssd1306_printf(Font_6x8, "%s", reason);
	ssd1306_UpdateScreen();
	HAL_Delay(1000);
}

///////////////////////////////////////////////////////////////////////////
// モジュール名 blockRunStartIfNeeded
// 処理概要     走行開始禁止条件に該当する場合に開始要求を解除する
// 引数         なし
// 戻り値       true:開始要求を解除した false:走行開始可能
///////////////////////////////////////////////////////////////////////////
static bool blockRunStartIfNeeded(void)
{
	bool abortedAuto = autoStart > 0U;
	if (autoStart > 0U && !autoRunState.configReady)
	{
		const char *reason = (autoRunConfigLoadResult == AUTO_RUN_CONFIG_LOAD_IO_ERROR) ?
			"SD READ ERROR" : "CFG REPAIR NG";
		motorCommandOut(0, 0);
		powerLineSensors(0);
		setupFlags.start = 0;
		autoStart = 0;
		autoStartAnalyze = 0;
		autoRunAbortSeries(&autoRunState);
		(void)finishBinaryLogStorage();
		showRunStartBlocked(reason);
		return true;
	}
	if (isRunStartAllowed())
	{
		return false;
	}

	motorCommandOut(0, 0);
	powerLineSensors(0);
	setupFlags.start = 0;
	autoStart = 0;
	autoStartAnalyze = 0;
	autoRunAbortSeries(&autoRunState);
	if (abortedAuto) (void)finishBinaryLogStorage();
	pattern.calibration = 1;
	showRunStartBlocked(getRunStartBlockReason());
	return true;
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 systemLoop
// 処理概要     メインループ
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void loopSystem(void)
{
	int16_t ret = 0;

	remoteRunService();
	// 手放し運転中にPCとの通信が途切れたら、機体だけで走り続けず停止する。
	if (patternTrace > 10 && patternTrace < 100 && emcStop == 0U && remoteRunAborting()) emcStop = STOP_REMOTE;

    // 緊急停止処理
	if (patternTrace > 10 && patternTrace < 100 && emcStop > 0)
	{
		goalTime = cntRun;
		patternTrace = 255;
		emergencyStop();
	}

	switch (patternTrace)
	{
	case 0:
		captureClearSession();
		if ((setupFlags.start || autoStart) && blockRunStartIfNeeded())
		{
			break;
		}

		if (autoStart > 1)
		{
			setADC2Standby(false);
			if (!autoRunPrepareRun(&autoRunState, autoStart, &autoRunCurrentPlan))
			{
				autoStart = 0U;
				autoStartAnalyze = 0;
				autoRunAbortSeries(&autoRunState);
				(void)finishBinaryLogStorage();
				showRunStartBlocked("auto_run source missing");
				break;
			}
			// 2次走行
			motorCommandOut(0, 0);

			// 目標速度調整
			// コース解析
			analysisDisplayBegin(autoRunModeName(autoRunCurrentPlan.requestedMode),
				autoRunCurrentPlan.requestedMode == AUTO_RUN_MODE_SLIP ? autoRunCurrentPlan.slipSourceLogNumber :
				autoRunCurrentPlan.primaryLogNumber);
			// endLog() で確定済みのバイナリを直接解析する。

			switch (autoRunCurrentPlan.requestedMode)
			{
			case AUTO_RUN_MODE_PRIMARY:
				// 一次走行が緊急停止して帰還した後のやり直し。解析せず通常ライン走行で走る。
				optimalTrace = BOOST_NONE;
				ret = 1;
				break;
			case AUTO_RUN_MODE_DISTANCE:
				ret = readLogDistance(autoRunCurrentPlan.primaryLogNumber);
				break;
			case AUTO_RUN_MODE_SLIP:
				ret = readLogDistanceSlip(autoRunCurrentPlan.primaryLogNumber,
					autoRunCurrentPlan.slipSourceLogNumber, showSlipAnalysisProgress);
				break;
			case AUTO_RUN_MODE_PATH:
				ret = routeBuildFromLog(autoRunCurrentPlan.primaryLogNumber,
					0U);
				break;
			case AUTO_RUN_MODE_PATH_CURVE:
				ret = routeBuildCurvatureFromLog(autoRunCurrentPlan.primaryLogNumber);
				break;
			case AUTO_RUN_MODE_SHORTCUT_CURVE:
				ret = routeBuildShortcutCurvatureFromLog(autoRunCurrentPlan.primaryLogNumber,
					shortcutSettings.maxLevel);
				break;
			case AUTO_RUN_MODE_SHORTCUT:
				ret = routeBuildFromLog(autoRunCurrentPlan.primaryLogNumber,
					shortcutSettings.maxLevel);
				break;
			default:
				ret = -1;
				break;
			}
			if(ret > 0)
			{
				// コース解析成功
				countdown = RUN_START_COUNTDOWN_MS; // 3秒カウントダウンを開始
				ssd1306_FillRectangle(0, 15, 127, 63, Black); // メイン表示空白埋め
				ssd1306_SetCursor(56, 28);
				ssd1306_printf(Font_16x26, "3");
				analysisDisplayEnd(); // カウントダウン画面を完成させてから転送へ戻す。

				patternTrace = 1;
			}
			else
			{
				// コース解析失敗
				ssd1306_FillRectangle(0, 15, 127, 63, Black); // メイン表示空白埋め
				ssd1306_SetCursor(30, 25);
				ssd1306_printf(Font_11x18, "Failed");
				ssd1306_SetCursor(20, 50);
				ssd1306_printf(Font_6x8, "Error %d", ret);
				analysisDisplayEnd(); // 失敗画面も描画途中で連続転送を再開しない。

				HAL_Delay(1000);

				patternTrace = 0;
				autoStart = 0;
				autoStartAnalyze = 0;
				autoRunAbortSeries(&autoRunState);
				(void)finishBinaryLogStorage();
			}
		}
		else
		{
			if (modeDSP)
			{
				setup();
			}
			else
			{
				// ディスプレイモジュールが接続されていない時
				setupNonDisp();
			}

			const bool startScreen = !modeDSP || pattern.display == HEX_START;
			const bool imuDisplay = modeDSP && pattern.display == HEX_SENSORS &&
				(pattern.sensors == TEST_IMU_DEG || pattern.sensors == TEST_IMU_ACCEL);
			const bool startCalibration = startScreen && pattern.calibration != 1;
			const bool imuRequired = setupFlags.start || autoStart || calibratIMU || imuDisplay || startCalibration;
			if (!imuRequired)
			{
				(void)setSetupIMUActive(false);
			}
			const bool pidScreen = pattern.display == HEX_PID_TRACE || pattern.display == HEX_PID_TRACE_OMEGA ||
				pattern.display == HEX_PID_SPEED;
			const bool motorTest = modeDSP && ((pidScreen && testFlags.trace_test) ||
				(pattern.display == HEX_SENSORS && pattern.sensors == TEST_MOTOR && testFlags.motor_test));
			const bool lineCalibration = modeDSP && pattern.display == HEX_CALIBRATION && pattern.calibration != 1;
			const bool setupStandby = !imuRequired && !lineCalibration && !motorTest &&
				!lineSensorPower && motorpwmL == 0 && motorpwmR == 0;
			setADC2Standby(setupStandby);

			if (setupFlags.start || autoStart)
			{
				if (blockRunStartIfNeeded())
				{
					break;
				}
				if (autoStart == 1U)
				{
					autoRunBeginSeries(&autoRunState);
					if (!autoRunPrepareRun(&autoRunState, 1U, &autoRunCurrentPlan))
					{
						autoStart = 0U;
						autoRunAbortSeries(&autoRunState);
						showRunStartBlocked("auto_run config invalid");
						break;
					}
					optimalTrace = BOOST_NONE;
				}

				motorCommandOut(0, 0);
				countdown = RUN_START_COUNTDOWN_MS; // 3秒カウントダウンを開始
				ssd1306_FillRectangle(0, 15, 127, 63, Black); // メイン表示空白埋め
				ssd1306_SetCursor(56, 28);
				ssd1306_printf(Font_16x26, "3");

				patternTrace = 1;
			}
			else if (setupStandby)
			{
				// 発進待ち・設定画面で次の割り込みまでCPUを休止する。
				__WFI();
			}
		}
		break;

	case 1:
		// カウントダウンスタート
		if (!captureCountdownAllowed() || remoteRunAborting()) {
			motorCommandOut(0, 0);
			countdown = 0;
			remoteRunCancel(REMOTE_RUN_REASON_LINK);
			setupFlags.start = 0;
			captureClearSession();
			showRunStartBlocked("BLE cancelled");
			patternTrace = 103;
			break;
		}
		if (modeDSP)
		{
			if (countdown == 2000)
			{
				ssd1306_SetCursor(56, 28);
				ssd1306_printf(Font_16x26, "2");
			}
			if (countdown == 1000)
			{
				ssd1306_SetCursor(56, 28);
				ssd1306_printf(Font_16x26, "1");
			}
		}

		// IMUのキャリブレーションが終了したら走行開始
		if (!calibratIMU && IMU_CalibrationReady() && !calibrateMotorCurrent && countdown == 0)
		{
			updateBatteryVoltage(); // 走行開始直前の電圧を反映
			if (!captureCountdownAllowed() || remoteRunAborting()) {
				motorCommandOut(0, 0);
				remoteRunCancel(REMOTE_RUN_REASON_LINK);
				captureClearSession();
				setupFlags.start = 0;
				showRunStartBlocked("BLE cancelled");
				patternTrace = 103;
				break;
			}
			powerLineSensors(1);   // ラインセンサ点灯
			pathFollowerCaptureRunStartSettings(); // SD有無に関係なく、今回の経路設定と周期を固定する
			applyControlGainGroup(controlGainGroupForMode(optimalTrace)); // ログ作成前に実使用ゲインを確定

			// SDカードに変数保存
			// PIDゲインを記録
			if (remoteRunActive())
			{
				// PCの速度設定はこの走行だけに使い、SDの保存値を書き換えない。旋回校正の結果だけ保存する。
				if (remoteRunCalibrated() && initMSD) writeLinesenval();
			}
			else if(autoStart <= 1)
			{
				if (autoStart == 1 && initMSD)
				{
					writeLinesenval(); // 1走目前に実施したラインセンサ校正値を保存
				}
				writePIDparameters(&lineTraceCtrl);
				if (initMSD) (void)writeControlGainProfiles(); // 一時的な直線用ゲインを保存しない
				writePIDparameters(&yawRateCtrl);

				writeTgtspeeds();  // 目標速度を保存
				if (initMSD) writeShortcutSettings(); // 手動走行・自動1走目前にUI変更値を保存
			}

			if (initMSD)
			{
				initLog(); // 番号付きバイナリの作業ファイル作成
				if (!initMSD || !logRecoveryIsReady()) {
					motorCommandOut(0, 0); autoStart = 0; setupFlags.start = 0;
					autoRunAbortSeries(&autoRunState);
					(void)finishBinaryLogStorage();
					showRunStartBlocked("BIN open failed");
					patternTrace = 103; break;
				}
			}

			// 変数初期化
			encRightMarker = 0;
			veloCtrl.Int = 0.0f;
			yawRateCtrl.Int = 0.0f;

			if (modeDSP)
			{
				ssd1306_StopDMA();	// 走行開始で画面更新停止
			}
			captureClearSession();
			patternTrace = 11;
		}
		break;

	case 11:
		// スタートマーカー通過までの走行
		if(optimalTrace == BOOST_DISTANCE)
		{
			if(PPAD[0].boostSpeed/2 > 1.5F)
			{
				setTargetSpeed(1.5F); // 目標速度
			}
			else
			{
				setTargetSpeed(PPAD[0].boostSpeed/2); // 目標速度
			}
			
		}
		else
		{
			setTargetSpeed(tgtParam.search); // 目標速度
		}
		// ライントレース
		motorCommandOutSynth(lineTraceCtrl.pwm, veloCtrl.pwm, 0);
		// motorCommandOut(veloCtrlL.pwm,veloCtrlR.pwm);

		// スタートマーカーを通過したら本走行に移行
		if (SGmarker > 0)
		{
			// 変数初期化
			// スリップ距離補正（パルス版）
			// スタート地点基準で状態を初期化
			// スリップ距離補正（パルス版）
			encTotalN = 0;
			encTotalL = 0;
			encTotalR = 0;
			encTotalOptimal = 0;
			encLog = 0;
			enc1 = 0;
			encCurve = 0;
			encChangeGain = 0;
			encClick = 0;
			cntRun = 0;
			cntLog = 0;
			SlipDetection_Reset(&slipV2);
			encCurrentCorr_p = 0;
			DistanceOptimal = 0;
			optimalIndex = 0;
			clearIMUval(); // IMU値初期化
			optimalIndex = 0;

			clearXYcie(); // 座標計算変数初期化
			courseReturnStartTracking(); // コースアウト後の帰還に使う原点をスタートマーカーにする
			if (isPathRunMode(optimalTrace))
			{
				pathFollowerReset();
			}

			if (initMSD)
			{
				if (!initMSD || !logRecoveryIsReady()) {
					autoStart = 0; setupFlags.start = 0;
					autoRunAbortSeries(&autoRunState);
					(void)finishBinaryLogStorage();
					showRunStartBlocked("BIN open failed");
					patternTrace = 103; break;
				}
				modeLOG = true; // log start
			}
			
			patternTrace = 12;
			break;
		}
		break;
	case 12:
		// 目標速度設定
		if (optimalTrace == BOOST_NONE)
		{
			// 探索走行
			setTargetSpeed(tgtParam.search);
			// ライントレース
			// motorCommandOutSynth(lineTraceOmegaFBCtrl.pwm, veloCtrl.pwm, 0);
			motorCommandOut(veloCtrlL.pwm,veloCtrlR.pwm);
		}
		else if (optimalTrace == BOOST_DISTANCE)
		{
			// 距離基準2次走行
			if (numPPADarry > 0)
			{
				if (optimalIndex >= numPPADarry)
				{
					optimalIndex = numPPADarry - 1;
				}
				const int32_t segmentPulse = encMM(CALCDISTANCE);		// セグメント距離をパルスに変換
				int32_t remainingPulse = encTotalOptimal - DistanceOptimal;	// セグメント内の残りパルス数
				if (segmentPulse > 0)
				{
					while (remainingPulse >= segmentPulse && (optimalIndex + 1) < numPPADarry)
					{
						DistanceOptimal += segmentPulse;	// 次の距離セグメントへ
						remainingPulse -= segmentPulse;		// セグメント内の残りパルス数を更新
						optimalIndex++;						// 速度計画インデックス更新
					}
				}
				if (remainingPulse < 0)
				{
					remainingPulse = 0;
					DistanceOptimal = encTotalOptimal;
				}
				// 速度計画から速度を取得
				boostSpeed = PPAD[optimalIndex].boostSpeed;
				if ((optimalIndex + 1) >= numPPADarry)
				{
					DistanceOptimal = encTotalOptimal - remainingPulse;
				}
			}
			else
			{
				boostSpeed = tgtParam.search;
			}
			// 目標速度に設定
			setTargetSpeed(boostSpeed);
			// モーター出力
			// motorCommandOutSynth(lineTraceOmegaFBCtrl.pwm, veloCtrl.pwm, 0);
			motorCommandOut(veloCtrlL.pwm,veloCtrlR.pwm);
		}
		else if (isPathRunMode(optimalTrace))
		{
			// 経路再走行。通常はヨーレート制御、ロスト時はライン制御へ連続的に切り替える。
			boostSpeed = pathFollowerGetTargetSpeedMps();
			setTargetSpeed(boostSpeed);
			uint16_t pathBlend = pathFollowerGetPathBlendPermille();
			int32_t steeringPwm = ((int32_t)yawRateCtrl.pwm * pathBlend)
				+ ((int32_t)lineTraceOmegaFBCtrl.pwm * (1000 - pathBlend));
			steeringPwm /= 1000;
			motorCommandOutSynth(0, veloCtrl.pwm, steeringPwm);
		}

		// 全モードでゴールマーカー確認後は角速度FBライン追従による減速・停止へ移る。
		if (SGmarker >= COUNT_GOAL)
		{
			goalTime = cntRun;
			enc1 = 0;
			// ゴール確認時の実速度から減速傾斜を始める。encCurrentN[pulse/ms]/[pulse/mm]=[m/s]
			goalStopBegin((float)encCurrentN / PULSE_MILLIMETER, HAL_GetTick());
			patternTrace = PATTERN_GOAL_STOP;
		}
		break;

	case PATTERN_GOAL_STOP:
	{
		if (modeDSP && !ssd1306_IsDMARunning())
		{
			ssd1306_UpdateScreen_DMA();        // 停止していた画面更新を再開
		}
		const uint32_t now = HAL_GetTick();
		// 停止指令（50mm未満はstop、以後0）と減速傾斜の大きい方を目標にし、段差的な全力逆転を避ける。
		const float commandSpeed_mps = (normalStopHolding || enc1 >= encMM(50)) ? 0.0F : tgtParam.stop;
		const float goalTarget_mps = normalStopHolding ? 0.0F : goalStopTargetSpeed(commandSpeed_mps, now);
		setTargetSpeed(goalTarget_mps);
		if (normalStopHolding)
		{
			// 速度0検出後は操舵を加えず、平均速度PIDで速度0の出力を保持する。
			motorCommandOutSynth(0, veloCtrl.pwm, 0);
		}
		else
		{
			// 減速中は一次走行と同じ角速度FBライン追従＋左右輪速度PID（1ms処理で計算）を出力する。
			motorCommandOut(veloCtrlL.pwm, veloCtrlR.pwm);
		}

		if (goalStopHoldComplete(goalTarget_mps <= 0.0F, now))
		{
			patternTrace = 102;
		}
		break;
	}

	case 102:
		setTargetSpeed(0);
		motorCommandOutSynth(0, 0, 0);
		courseReturnStopTracking(); // 正常終了では帰還しない

		int16_t savedLogNo = 0;
		bool logSaved = false;
		if (modeDSP)
		{
			ssd1306_FillRectangle(0, 15, 127, 63, Black);
			ssd1306_SetCursor(0, 16);
			if (modeLOG) ssd1306_printf(Font_7x10, "Log %d", getLastLogNumber());
			else ssd1306_printf(Font_7x10, "Time");
			ssd1306_SetCursor(0, 28);
			ssd1306_printf(Font_11x18, "%6.3f[s]", (float)goalTime / 1000);
		}
		if (modeLOG) logSaved = saveRunLog();
		else if (modeDSP) showRunLogStatus("SD No log", "BLE Skipped");

		if (autoStart > 0)
		{
			if (logSaved)
			{
				savedLogNo = getLastLogNumber();
			}
			bool primaryRouteValid = (autoRunCurrentPlan.requestedMode != AUTO_RUN_MODE_PRIMARY) ||
				logLastPrimaryRouteValid();
			if (!primaryRouteValid || !autoRunCompleteRun(&autoRunState, &autoRunCurrentPlan, savedLogNo,
				(emcStop == 0U), logSaved))
			{
				if (modeDSP)
				{
					ssd1306_FillRectangle(0, 15, 127, 47, Black);
					ssd1306_SetCursor(0, 16);
					ssd1306_printf(Font_7x10, "Auto stop");
					ssd1306_SetCursor(0, 32);
					if (!logSaved)
						ssd1306_printf(Font_7x10, "Log failed");
					else if (!primaryRouteValid)
						ssd1306_printf(Font_6x8, "Route reason %u", logLastPrimaryRouteReason());
					else
						ssd1306_printf(Font_7x10, "Run invalid");
				}
				autoStart = 0;
				autoStartAnalyze = 0;
				autoRunAbortSeries(&autoRunState);
			}

			if (autoStart == 0U)
			{
				(void)finishBinaryLogStorage();
				patternTrace = 103;
				break;
			}
			if (autoStart >= 5U)
			{
				autoStart = 0U;
				autoStartAnalyze = 0;
				autoRunAbortSeries(&autoRunState);
				bool storageReady = finishBinaryLogStorage();
				if (modeDSP && storageReady)
				{
					ssd1306_FillRectangle(0, 15, 127, 26, Black);
					ssd1306_SetCursor(0, 16);
					ssd1306_printf(Font_7x10, "Auto run finish");
				}

				patternTrace = 103;
				break;
			}
			else
			{
				autoStartAnalyze = savedLogNo;
				autoStart++;
				resetForNextAutoRun(); // 走行準備へ

				if (modeDSP) HAL_Delay(AUTO_RUN_LOG_STATUS_DISPLAY_MS);
				patternTrace = 0;
				break;
			}
		}
		else
		{
			(void)finishBinaryLogStorage();
		}

		patternTrace = 103;
		break;

	case 103:
		motorCommandOutSynth(0, 0, 0);
		powerLineSensors(0);
		powerMarkerSensors(0);

		// 手放し運転が正常に終わったら、次走の指示を受けられる発進待ちへ戻る。
		if (remoteRunFinish())
		{
			resetToStandby();
			break;
		}
		// リセット待ち
		if(swValTact == SW_PUSH)
		{
			while (swValTact == SW_PUSH)
			{
				(void)setSetupIMUActive(false);
				setADC2Standby(true);
				__WFI(); // スイッチが離されるまで待つ。
			}
			resetToStandby();
		}
		else
		{
			(void)setSetupIMUActive(false);
			setADC2Standby(true);
			__WFI();
		}
		break;

	case PATTERN_COURSE_RETURN:
	{
		// モーター出力は1ms処理が行う。ここでは中止要求・表示・終了後の遷移だけを扱う。
		if (swValTact == SW_PUSH) courseReturnRequestAbort();
		const CourseReturnPhase returnPhase = courseReturnGetPhase();
		if (modeDSP && returnPhase != shownReturnPhase)
		{
			shownReturnPhase = returnPhase;
			if (returnPhase == COURSE_RETURN_FAILED)
				showCourseReturnStatus("Ret NG", courseReturnFailName(courseReturnGetFail()));
			else
				showCourseReturnStatus("Return", courseReturnPhaseName(returnPhase));
		}
		if (returnPhase == COURSE_RETURN_DONE)
		{
			motorCommandOut(0, 0);
			if (autoStart > 0U)
			{
				// 自動走行中は、スタートマーカー手前の白線上から次走を始める。
				courseReturnStopTracking();
				autoStart++;
				resetForNextAutoRun();
				patternTrace = 0;
			}
			else
			{
				resetToStandby(); // スタートマーカー手前の白線上で発進待ちへ戻る
			}
		}
		else if (returnPhase == COURSE_RETURN_FAILED || returnPhase == COURSE_RETURN_IDLE)
		{
			// 中止理由を表示したままリセット待ちへ移る。スイッチ中止では押下中のため発進待ちへ戻る。
			courseReturnStopTracking();
			autoStart = 0U;
			autoStartAnalyze = 0;
			autoRunAbortSeries(&autoRunState);
			patternTrace = 103;
		}
		break;
	}

	default:
		break;
	} // switch case

	if (patternTrace > 10 && patternTrace < 100) // 走行中のみ処理（制御出力の後に実行）
	{
		logWriteTask(); // 割り込み外でSD書き込みを実行する
	}
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 emergencyStop
// 処理概要     緊急停止処理
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void emergencyStop(void)
{
	// 機体停止処理
	bool stopped = false;
	uint32_t stoppedTick = 0U;
	setTargetSpeed(0);
	do
	{
		motorCommandOutSynth(0, veloCtrl.pwm, 0);
	} while (!stopMotorHoldComplete(&stopped, &stoppedTick));
	motorCommandOut(0, 0);
	
	if (modeDSP && !ssd1306_IsDMARunning())
	{
		ssd1306_UpdateScreen_DMA();        // 停止していた画面更新を再開
	}

	if (modeDSP)
	{
		ssd1306_FillRectangle(0, 15, 127, 63, Black); // メイン表示空白埋め

		ssd1306_SetCursor(0, 15);
		ssd1306_printf(Font_11x18, "EMS!! %d", autoStartAnalyze);

		ssd1306_SetCursor(0, 35);
		switch (emcStop)
		{
		case STOP_ANGLE_X:
			ssd1306_printf(Font_7x10, "ANGLE_X");
			break;
		case STOP_ANGLE_Y:
			ssd1306_printf(Font_7x10, "ANGLE_Y");
			break;
		case STOP_ENCODER_STOP:
			ssd1306_printf(Font_7x10, "ENCODER_STOP");
			break;
		case STOP_LINESENSOR_BRIGHT:
			ssd1306_printf(Font_7x10, "LINESENSOR B");
			break;
		case STOP_LINESENSOR_UNBRIGHT:
			ssd1306_printf(Font_7x10, "LINESENSOR UB");
			break;
		case STOP_OVERSPEED:
			ssd1306_printf(Font_7x10, "OVERSPEED");
			break;
		case STOP_LOCALIZATION:
			ssd1306_printf(Font_7x10, "LOCALIZATION");
			break;
		case STOP_REMOTE:
			ssd1306_printf(Font_7x10, "BLE LOST");
			break;
		}
	}

	// 手放し運転では、PCから止められない自動帰還を行わない。
	if (remoteRunActive()) courseReturnStopTracking();

	// 帰還する停止では、SD保存の完了だけ待って戻る。BLE送信は行わず、ログは後でSDから取り込む。
	const bool returnPlanned = courseReturnCanBegin(emcStop) == COURSE_RETURN_START_OK;
	logTransferSetSuppressed(returnPlanned);
	const bool savingLog = initMSD && modeLOG;
	bool logSaved = false;
	if (savingLog) logSaved = saveRunLog();
	else if (initMSD) endTempFile();
	logTransferSetSuppressed(false);

	bool storageReady = finishBinaryLogStorage();
	if (modeDSP && !savingLog && !storageReady) {
		showRunLogStatus("SD Unavailable", "BLE Skipped");
	}
	// 自動走行は、帰還する停止でログを保存できた場合だけ続ける。5走目までで終了する。
	const bool continueAuto = returnPlanned && autoStart > 0U && autoStart < 5U && logSaved && storageReady &&
		autoRunFailRun(&autoRunState, &autoRunCurrentPlan);
	if (!continueAuto)
	{
		autoStart = 0U;
		autoStartAnalyze = 0;
		autoRunAbortSeries(&autoRunState);
	}

	// コースアウトとPATH系の軌跡逸脱では、SDへのログ保存が終わってからスタートマーカー手前へ戻る。
	const CourseReturnStartResult returnStart = courseReturnBegin(emcStop);
	if (returnStart == COURSE_RETURN_START_OK)
	{
		shownReturnPhase = COURSE_RETURN_IDLE;
		patternTrace = PATTERN_COURSE_RETURN;
		return;
	}
	courseReturnStopTracking();
	autoStart = 0U;
	autoStartAnalyze = 0;
	autoRunAbortSeries(&autoRunState);
	if (modeDSP && returnStart != COURSE_RETURN_START_NOT_COURSE_OUT &&
		returnStart != COURSE_RETURN_START_DISABLED)
	{
		showCourseReturnStatus("No ret", courseReturnStartResultName(returnStart));
	}
	patternTrace = 103;
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 resetForNextAutoRun
// 処理概要     自動走行の次走を始める前に、前の走行のマーカー・停止・ライン状態を初期化する
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
static void resetForNextAutoRun(void)
{
	powerLineSensors(0);
	powerMarkerSensors(0);
	SGmarker = 0;	// スタートマーカー通過フラグクリア
	initMarkerSensor();	// マーカーセンサ初期化
	resetEmcStop();	// 緊急停止フラグクリア
	clearMarkerProcessState();	// マーカーセンサ処理状態クリア
	lineTraceOmegaFBCtrl.Int = 0;
	encTotalN = 0;	// エンコーダ総パルス数クリア
	stateCrossLine = false;		// クロスライン検出状態クリア
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 resetToStandby
// 処理概要     ソフトウェアリセットで初期化し、発進待ちへ戻る
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
static void resetToStandby(void)
{
	courseReturnStopTracking();
	setADC2Standby(false);
	softreset = true;				// ソフトウェアリセット実行
	initSystem();			// 初期化処理実行
	initMarkerSensor();	// マーカーセンサ初期化
	resetEmcStop();		// 緊急停止フラグクリア
	setupFlags.start= 0;	// スタートフラグクリア
	autoStart = 0;			// 自動走行フラグクリア
	optimalTrace = 0;		// 2次走行モードクリア
	pattern.display = HEX_START; // 16進表示モードクリア
	pattern.calibration = 1; // 拡張UIなしでも入力待ちに戻る。
	pattern.beforeHex = 255;	// 16進表示モードクリア
	encClick = 0;				// ホイールクリッククリア
	encTotalN = 0;				// エンコーダ総パルス数クリア
	lineTraceOmegaFBCtrl.Int = 0;
	stateCrossLine = false;		// クロスライン検出状態クリア
	clearMarkerProcessState();	// マーカーセンサ処理状態クリア
	softreset = false;			// ソフトウェアリセット状態を解除
	patternTrace = 0;
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 countDown
// 処理概要     カウントダウン
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void countDown(void)
{
	if (countdown > 0)
	{
		countdown--;
		if (countdown == RUN_START_COUNTDOWN_MS - RUN_START_CALIBRATION_DELAY_MS)
		{
			IMU_StartCalibration(); // 取得間隔とサンプル数はIMU.hの校正設定に従う
			calibrateMotorCurrent = true;
		}
	}
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 resetLineGainState
// 処理概要     停止中のゲイン組切替時に前走の一時ゲインとROC保持状態を破棄する
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void resetLineGainState(void)
{
	lineGainChanged = false;
	beforeGainP = beforeGainD = 0;
	lineCurveGainHold = false;
	encChangeGain = 0;
	lineGainLog = (LineGainLog){0};
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 changeGain
// 処理概要     ROCに応じてゲインを切り替える
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void changeGain(void)
{
	static bool softresetHandled = false;
	bool useStraightGain = false;
	bool useCrossLineGain = false;

	// ソフトウェアリセット時はゲイン変更状態を初期化する
	if (softreset && !softresetHandled)
	{
		if (lineGainChanged)
		{
			lineTraceOmegaFBCtrl.kp = beforeGainP;
			lineTraceOmegaFBCtrl.kd = beforeGainD;
		}
		beforeGainP = 0;
		beforeGainD = 0;
		lineGainChanged = false;
		lineCurveGainHold = false;
		encChangeGain = 0;
		softresetHandled = true;
	}
	else if (!softreset)
	{
		softresetHandled = false;
	}
	lineGainLog = (LineGainLog){.rocNow_mm = rocrun};
	const bool curveHoldBefore = lineCurveGainHold;

	// DISTANCE/SLIPは速度計画のROCだけで切り替え、実測の揺れを判定へ戻さない。
	if (optimalTrace == BOOST_DISTANCE && numPPADarry > 0)
	{
		uint16_t rocIndexEnter = optimalIndex + GAIN_CHANGE_LOOKAHEAD_ENTER; // 先読みROCのインデックス
		uint16_t rocIndexExit = optimalIndex + GAIN_CHANGE_LOOKAHEAD_EXIT; // 復帰判定用の先読みROCインデックス
		float rocEnter = 0.0F;
		float rocExit = 0.0F;
		bool curvePredicted = false;
		bool straightStable = false;
		useStraightGain = true; // デフォルトは直線用ゲイン

		// インデックスが配列範囲を超えないようにガード
		if (rocIndexEnter >= (uint16_t)numPPADarry)
		{
			rocIndexEnter = (uint16_t)(numPPADarry - 1);
		}
		if (rocIndexExit >= (uint16_t)numPPADarry)
		{
			rocIndexExit = (uint16_t)(numPPADarry - 1);
		}

		// 進入4点先・復帰2点先の計画ROCを使い、従来の閾値と保持距離を維持する。
		rocEnter = PPAD[rocIndexEnter].ROC;
		rocExit = PPAD[rocIndexExit].ROC;

		curvePredicted = (rocEnter <= GAIN_CHANGE_ROC_ENTER);
		straightStable = (rocExit >= GAIN_CHANGE_ROC_EXIT);
		lineGainLog.planEnterRoc_mm = PPAD[rocIndexEnter].ROC;
		lineGainLog.planExitRoc_mm = PPAD[rocIndexExit].ROC;
		// reason bit0（旧実測ROCによる進入）は予約とし、版2では立てない。
		if (PPAD[rocIndexEnter].ROC <= GAIN_CHANGE_ROC_ENTER) lineGainLog.reason |= 2U;

		if (lineCurveGainHold)
		{
			// カーブを抜けきるまでカーブ用ゲインを維持する
			useStraightGain = false;

			if (straightStable)
			{
				// 直線が一定距離続いたら直線用ゲインに戻す
				if (encChangeGain > encMM(GAIN_CHANGE_STRAIGHT_STABLE_MM))
				{
					lineCurveGainHold = false;
					encChangeGain = 0;
					useStraightGain = true;
				}
			}
			else
			{
				// 直線安定が途切れたので復帰用の距離カウントをやり直す
				encChangeGain = 0;
			}
		}
		else
		{
			// 高速直線から急カーブへは先読みROCで早めにカーブ用ゲインへ切替える
			if (curvePredicted)
			{
				lineCurveGainHold = true;
				encChangeGain = 0;
				useStraightGain = false;
			}
		}
		if (lineCurveGainHold && straightStable) lineGainLog.reason |= 8U;
	}
	else
	{
		lineCurveGainHold = false;
		encChangeGain = 0;
		lineGainLog.reason |= 64U;
	}

	// クロスライン検出時のゲイン切り替え
	if (optimalTrace == BOOST_NONE && stateCrossLine)
	{
		useCrossLineGain = true;
		lineGainLog.reason |= 32U;
	}
	lineGainLog.state = useCrossLineGain ? 4U : (useStraightGain ? 2U :
		((optimalTrace == BOOST_DISTANCE && numPPADarry > 0) ? 3U : 1U));
	lineGainLog.curveHold = lineCurveGainHold ? 1U : 0U;
	lineGainLog.stablePulse = encChangeGain;
	if (lineCurveGainHold) lineGainLog.reason |= 4U;
	if (curveHoldBefore && !lineCurveGainHold) lineGainLog.reason |= 16U;

	if (useStraightGain || useCrossLineGain)
	{
		if (!lineGainChanged)
		{
			beforeGainP = lineTraceOmegaFBCtrl.kp;
			beforeGainD = lineTraceOmegaFBCtrl.kd;
			lineTraceOmegaFBCtrl.kp = useCrossLineGain ? TRACE_CROSSLINE_KP : 2;
			lineTraceOmegaFBCtrl.kd = useStraightGain ? TRACE_STRAIGHT_KD : 0;
			lineGainChanged = true;
		}
	}
	else
	{
		if (lineGainChanged)
		{
			lineTraceOmegaFBCtrl.kp = beforeGainP;
			lineTraceOmegaFBCtrl.kd = beforeGainD;
			beforeGainP = 0;
			beforeGainD = 0;
			lineGainChanged = false;
		}
	}
}
/////////////////////////////////////////////////////////////////////
// モジュール名 getADC2
// 処理概要     AD値の取得
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void getADC2(void)
{
	getMotorAD(analogVal2[0], analogVal2[1]);
	getBatteryAD(analogVal2[2]);
	getSwitchAD(analogVal2[3]);
	++adc2FrameSequence;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 Control_ApplyMarkerCorrection_p
// 処理概要     マーカー補正値をスリップ補正後パルスへ反映する
// 引数         diff_p: 補正量[パルス]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void Control_ApplyMarkerCorrection_p(int32_t diff_p)
{
	encTotalOptimal -= diff_p;	// 走行距離の補正反映
}
int32_t Control_GetEncCurrentCorr_p(void)
{
	return encCurrentCorr_p;
}

///////////////////////////////////////////////////////////////////////////
// モジュール名 applyTargetSpeedStoredValue
// 処理概要     targetSpeeds.txtの保存値を速度パラメータへ反映する
// 引数         index:速度パラメータ番号, value:保存値
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
static void applyTargetSpeedStoredValue(int16_t index, int16_t value)
{
    const float converted = (float)value / SPEED_PARAM_STORAGE_SCALE;
    switch (index)
    {
#define SPEED_PARAM_APPLY(member, initial, label, step, minimum, maximum, unit, metadata) \
        case SPEED_PARAM_##member: tgtParam.member = converted; break;
        SPEED_PARAM_FIELDS(SPEED_PARAM_APPLY)
#undef SPEED_PARAM_APPLY
        default: break;
    }
}
/////////////////////////////////////////////////////////////////////
// モジュール名 setEncoderVal
// 処理概要     エンコーダ値を変数に加算する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void setEncoderVal(void)
{
	int32_t dEncUse_p = (int32_t)encCurrentN;
	encCurrentCorr_p = dEncUse_p;

	// 外部変数
	enc1 += dEncUse_p;				// 通常トレース用
	encRightMarker += dEncUse_p;	// ゴールマーカ判定用
	encCurve += dEncUse_p;			// カーブ処理用
	encChangeGain += dEncUse_p;		// ゲイン変更用
	encTotalOptimal += dEncUse_p; 	// 2次走行用
	encLog += dEncUse_p;			// 一定距離ごとにログを保存する用
	encClick += encCurrentL;		// ホイールクリック用
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 writeTgtspeeds
// 処理概要     共通定義の保存順で34項目の速度パラメータをSDへ記録する
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void writeTgtspeeds(void)
{
    FIL fil;
    char fileName[30] = PATH_SETTING;
    strcat(fileName, FILENAME_TARGET_SPEED);
    strcat(fileName, ".txt");
    if (f_open(&fil, fileName, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
    {
#define SPEED_PARAM_FORMAT(member, initial, label, step, minimum, maximum, unit, metadata) SPEED_PARAM_STORAGE_FORMAT
#define SPEED_PARAM_VALUE(member, initial, label, step, minimum, maximum, unit, metadata) \
        , (int32_t)roundf(tgtParam.member * SPEED_PARAM_STORAGE_SCALE)
        f_printf(&fil, SPEED_PARAM_FIELDS(SPEED_PARAM_FORMAT) SPEED_PARAM_FIELDS(SPEED_PARAM_VALUE));
#undef SPEED_PARAM_FORMAT
#undef SPEED_PARAM_VALUE
        f_close(&fil);
    }
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 readTgtspeeds
// 処理概要     速度パラメータをSDカードから読み取る
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void readTgtspeeds(void)
{
	FIL fil;
	FRESULT fresult;
	char fileName[30] = PATH_SETTING;
	TCHAR paramStr[100];
	int values[TARGET_SPEED_PARAM_COUNT] = {0};
	int defaults[TARGET_SPEED_PARAM_COUNT];
	int minimums[TARGET_SPEED_PARAM_COUNT] = {
#define SPEED_PARAM_MIN(member, initial, label, step, minimum, maximum, unit, metadata) (int)((minimum) * SPEED_PARAM_STORAGE_SCALE),
        SPEED_PARAM_FIELDS(SPEED_PARAM_MIN)
#undef SPEED_PARAM_MIN
    };
    int maximums[TARGET_SPEED_PARAM_COUNT] = {
#define SPEED_PARAM_MAX(member, initial, label, step, minimum, maximum, unit, metadata) (int)((maximum) * SPEED_PARAM_STORAGE_SCALE),
        SPEED_PARAM_FIELDS(SPEED_PARAM_MAX)
#undef SPEED_PARAM_MAX
    };
	bool present[TARGET_SPEED_PARAM_COUNT] = {false};
	bool repair = false;
    const float defaultSpeedValues[TARGET_SPEED_PARAM_COUNT] = {
#define SPEED_PARAM_CURRENT(member, initial, label, step, minimum, maximum, unit, metadata) tgtParam.member,
        SPEED_PARAM_FIELDS(SPEED_PARAM_CURRENT)
#undef SPEED_PARAM_CURRENT
    };
	for (int16_t i = 0; i < TARGET_SPEED_PARAM_COUNT; i++)
	{
		defaults[i] = (int)lroundf(defaultSpeedValues[i] * SPEED_PARAM_STORAGE_SCALE);

	}

	// ファイル読み込み
	strcat(fileName, FILENAME_TARGET_SPEED);					  // ファイル名追加
	strcat(fileName, ".txt");									  // 拡張子追加
	fresult = f_open(&fil, fileName, FA_OPEN_EXISTING | FA_READ); // ファイルを開く

	if (fresult == FR_OK)
	{
		// speedParamの定義順で読み取る。途中で終端した場合はそこで打ち切る。
		for (int16_t i = 0; i < TARGET_SPEED_PARAM_COUNT; i++)
		{
			int16_t value = 0;
			if (f_gets(paramStr, SPEED_PARAM_STORAGE_FIELD_BYTES + 1U, &fil) == NULL)
			{
				repair = true;
				break;
			}
			if (sscanf(paramStr, SPEED_PARAM_STORAGE_READ_FORMAT, &value) != 1)
			{
				repair = true;
				break;
			}
			values[i] = (int)value;
			present[i] = true;
		}
		f_close(&fil);
	}
	else
	{
		repair = true;
	}

	// 旧19項目のファイルでは、PATH系の曲率別速度へ共用していた保存値を引き継ぐ。
#define SPEED_PARAM_INHERIT(member, source) \
	if (!present[SPEED_PARAM_##member] && present[SPEED_PARAM_##source]) \
	{ \
		values[SPEED_PARAM_##member] = values[SPEED_PARAM_##source]; \
		present[SPEED_PARAM_##member] = true; \
		repair = true; \
	}
	SPEED_PARAM_INHERIT_FIELDS(SPEED_PARAM_INHERIT)
#undef SPEED_PARAM_INHERIT

	repair = sdRepairSparseSettings(values, present, defaults,
		minimums, maximums, TARGET_SPEED_PARAM_COUNT) || repair;
	for (int16_t i = 0; i < TARGET_SPEED_PARAM_COUNT; i++)
	{
		applyTargetSpeedStoredValue(i, (int16_t)values[i]);
	}
	if (repair)
	{
		writeTgtspeeds();
	}
}
///////////////////////////////////////////////////////////////////////////
// モジュール名 checkCrossLine
// 処理概要     ラインセンサのクロスライン検出
// 引数         なし
// 戻り値       なし
///////////////////////////////////////////////////////////////////////////
void checkCrossLine(void)
{
	static int32_t encCrossLine = 0;

	if (isLineSensorCalibrationValid())
	{
		// 中央2センサが閾値以上かつ、外側1センサが閾値以上でクロスライン検出
		if((lSensorCari[4] > TRACE_CROSSLINE_TH && lSensorCari[5] > TRACE_CROSSLINE_TH)
		&& (lSensorCari[3] > TRACE_CROSSLINE_TH || lSensorCari[6] > TRACE_CROSSLINE_TH))
		{
			// 両センサが白を検出
			if (!stateCrossLine)
			{
				stateCrossLine = true;
				encCrossLine = encTotalN;	// クロスライン通過時のエンコーダ値を保存
			}
		}
		
		if (stateCrossLine)
		{
			if((encTotalN - encCrossLine) > encMM(TRACE_CROSSLINE_DISTANCE))
			{
				// クロスラインから離れたらゲインを元に戻す
				stateCrossLine = false;
			}
		}
	}
}

