//====================================//
// インクルード
//====================================//
#include "autoRun.h"

#include <stdio.h>
#include <string.h>

//====================================//
// グローバル変数の宣言、定義
//====================================//
AutoRunState autoRunState = {0};
static uint32_t autoRunSeriesEpoch;

static const AutoRunMode defaultModes[AUTO_RUN_CONFIG_SLOT_COUNT] = {
	AUTO_RUN_MODE_DISTANCE,
	AUTO_RUN_MODE_SLIP,
	AUTO_RUN_MODE_PATH,
	AUTO_RUN_MODE_SHORTCUT
};

//====================================//
// プロトタイプ宣言
//====================================//

/////////////////////////////////////////////////////////////////////
// モジュール名 resetSeriesState
// 処理概要     設定を維持したままオートスタート系列の実行状態を初期化する
// 引数         state: オートスタート状態
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void resetSeriesState(AutoRunState *state)
{
	state->seriesActive = false;
	state->currentPlanValid = false;
	state->currentRunNumber = 0U;
	state->previousMode = AUTO_RUN_MODE_INVALID;
	state->currentMode = AUTO_RUN_MODE_INVALID;
	state->currentSpeedSet = AUTO_RUN_SPEED_SET_SCREEN;
	state->firstLogNumber = 0;
	state->previousLogNumber = 0;
	state->slipSourceLogNumber = 0;
	state->currentPrimaryLogNumber = 0;
	state->nextSlot = 0U;
	state->currentConsumesSlot = false;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunSetDefaults
// 処理概要     オートスタート2～5走目の既定方式を設定する
// 引数         modes: 既定方式の格納先
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void autoRunSetDefaults(AutoRunMode modes[AUTO_RUN_CONFIG_SLOT_COUNT])
{
	if (modes == NULL)
	{
		return;
	}
	memcpy(modes, defaultModes, sizeof(defaultModes));
}

/////////////////////////////////////////////////////////////////////
// モジュール名 parseMode
// 処理概要     方式名を列挙値へ変換する
// 引数         text: 方式名, length: 文字数, mode: 変換結果
// 戻り値       true: 変換成功 false: 未対応の方式名
/////////////////////////////////////////////////////////////////////
static bool parseMode(const char *text, size_t length, AutoRunMode *mode)
{
	if (length == 8U && memcmp(text, "DISTANCE", 8U) == 0)
	{
		*mode = AUTO_RUN_MODE_DISTANCE;
		return true;
	}
	if (length == 4U && memcmp(text, "SLIP", 4U) == 0)
	{
		*mode = AUTO_RUN_MODE_SLIP;
		return true;
	}
	if (length == 4U && memcmp(text, "PATH", 4U) == 0)
	{
		*mode = AUTO_RUN_MODE_PATH;
		return true;
	}
	if (length == 10U && memcmp(text, "PATH_CURVE", 10U) == 0)
	{
		*mode = AUTO_RUN_MODE_PATH_CURVE;
		return true;
	}
	if (length == 8U && memcmp(text, "SHORTCUT", 8U) == 0)
	{
		*mode = AUTO_RUN_MODE_SHORTCUT;
		return true;
	}
	if (length == 14U && memcmp(text, "SHORTCUT_CURVE", 14U) == 0)
	{
		*mode = AUTO_RUN_MODE_SHORTCUT_CURVE;
		return true;
	}
	return false;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 isPathMode
// 処理概要     PATH系の速度群を使う方式か判定する
// 引数         mode: 走行方式
// 戻り値       true: PATH/SHORTCUT/PATH_CURVE/SHORTCUT_CURVE false: その他
/////////////////////////////////////////////////////////////////////
static bool isPathMode(AutoRunMode mode)
{
	return mode == AUTO_RUN_MODE_PATH || mode == AUTO_RUN_MODE_SHORTCUT ||
		mode == AUTO_RUN_MODE_PATH_CURVE || mode == AUTO_RUN_MODE_SHORTCUT_CURVE;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 parseSpeedSet
// 処理概要     速度群名（PATHまたはMAX）を列挙値へ変換する
// 引数         text: 速度群名, length: 文字数, speedSet: 変換結果
// 戻り値       true: 変換成功 false: 未対応の速度群名
/////////////////////////////////////////////////////////////////////
static bool parseSpeedSet(const char *text, size_t length, AutoRunSpeedSet *speedSet)
{
	if (length == 4U && memcmp(text, "PATH", 4U) == 0)
	{
		*speedSet = AUTO_RUN_SPEED_SET_PATH;
		return true;
	}
	if (length == 3U && memcmp(text, "MAX", 3U) == 0)
	{
		*speedSet = AUTO_RUN_SPEED_SET_MAX;
		return true;
	}
	return false;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 trimField
// 処理概要     CSVフィールド両端の空白とタブを除外する
// 引数         start: 開始位置, end: 終端位置
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void trimField(const char **start, const char **end)
{
	while (*start < *end && (**start == ' ' || **start == '\t'))
	{
		(*start)++;
	}
	while (*end > *start && ((*end)[-1] == ' ' || (*end)[-1] == '\t'))
	{
		(*end)--;
	}
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunParseConfig
// 処理概要     オートスタート方式設定を検証して走行番号ごとに割り当てる
//              各行は「走行番号,方式」またはPATH系方式だけ「走行番号,方式,速度群(PATH/MAX)」
// 引数         text: 設定ファイル本文, modes: 走行2～5の方式格納先,
//              speedSets: 走行2～5の速度群指定の格納先（NULLなら格納しない）。省略した行はSCREEN
// 戻り値       true: 全設定が有効 false: 欠落・不正・依存関係違反
/////////////////////////////////////////////////////////////////////
bool autoRunParseConfig(const char *text, AutoRunMode modes[AUTO_RUN_CONFIG_SLOT_COUNT],
	AutoRunSpeedSet speedSets[AUTO_RUN_CONFIG_SLOT_COUNT])
{
	AutoRunMode parsed[AUTO_RUN_CONFIG_SLOT_COUNT] = {AUTO_RUN_MODE_INVALID};
	AutoRunSpeedSet parsedSpeedSets[AUTO_RUN_CONFIG_SLOT_COUNT] = {AUTO_RUN_SPEED_SET_SCREEN};
	bool seen[AUTO_RUN_CONFIG_SLOT_COUNT] = {false};
	const char *line;

	if (text == NULL || modes == NULL)
	{
		return false;
	}

	line = text;
	while (*line != '\0')
	{
		const char *lineEnd = line;
		const char *comma;
		const char *runStart;
		const char *runEnd;
		const char *modeStart;
		const char *modeEnd;
		unsigned long runNumber;
		AutoRunMode mode;
		AutoRunSpeedSet speedSet = AUTO_RUN_SPEED_SET_SCREEN;

		while (*lineEnd != '\0' && *lineEnd != '\n' && *lineEnd != '\r')
		{
			lineEnd++;
		}
		if (lineEnd == line)
		{
			return false;
		}

		comma = memchr(line, ',', (size_t)(lineEnd - line));
		if (comma == NULL)
		{
			return false;
		}
		// 3番目の項目（速度群）は省略できる。4項目以上は不正
		const char *speedComma = memchr(comma + 1, ',', (size_t)(lineEnd - comma - 1));
		if (speedComma != NULL && memchr(speedComma + 1, ',', (size_t)(lineEnd - speedComma - 1)) != NULL)
		{
			return false;
		}
		runStart = line;
		runEnd = comma;
		modeStart = comma + 1;
		modeEnd = (speedComma != NULL) ? speedComma : lineEnd;
		trimField(&runStart, &runEnd);
		trimField(&modeStart, &modeEnd);
		if (runStart == runEnd || (runEnd - runStart) != 1 || *runStart < '2' || *runStart > '5')
		{
			return false;
		}
		runNumber = (unsigned long)(*runStart - '0');
		if (!parseMode(modeStart, (size_t)(modeEnd - modeStart), &mode))
		{
			return false;
		}
		if (speedComma != NULL)
		{
			const char *speedStart = speedComma + 1;
			const char *speedEnd = lineEnd;
			trimField(&speedStart, &speedEnd);
			// 速度群はPATH系方式だけ指定できる
			if (!isPathMode(mode) || !parseSpeedSet(speedStart, (size_t)(speedEnd - speedStart), &speedSet))
			{
				return false;
			}
		}

		unsigned int slot = (unsigned int)runNumber - 2U;
		if (seen[slot])
		{
			return false;
		}
		seen[slot] = true;
		parsed[slot] = mode;
		parsedSpeedSets[slot] = speedSet;

		if (*lineEnd == '\r' && lineEnd[1] == '\n')
		{
			line = lineEnd + 2;
		}
		else if (*lineEnd != '\0')
		{
			line = lineEnd + 1;
		}
		else
		{
			line = lineEnd;
		}
	}

	for (unsigned int slot = 0U; slot < AUTO_RUN_CONFIG_SLOT_COUNT; slot++)
	{
		if (!seen[slot])
		{
			return false;
		}
	}
	for (unsigned int slot = 0U; slot < AUTO_RUN_CONFIG_SLOT_COUNT; slot++)
	{
		if (parsed[slot] == AUTO_RUN_MODE_SLIP &&
			(slot == 0U || parsed[slot - 1U] != AUTO_RUN_MODE_DISTANCE))
		{
			return false;
		}
	}
	memcpy(modes, parsed, sizeof(parsed));
	if (speedSets != NULL)
	{
		memcpy(speedSets, parsedSpeedSets, sizeof(parsedSpeedSets));
	}
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunFormatConfig
// 処理概要     オートスタート方式設定を走行番号順のCSV文字列にする
// 引数         modes: 方式配列, speedSets: 速度群指定（NULLなら全行省略）, buffer: 出力先, capacity: 出力容量, length: 出力長
// 戻り値       true: 変換成功 false: 方式・速度群または容量が不正
/////////////////////////////////////////////////////////////////////
bool autoRunFormatConfig(const AutoRunMode modes[AUTO_RUN_CONFIG_SLOT_COUNT],
	const AutoRunSpeedSet speedSets[AUTO_RUN_CONFIG_SLOT_COUNT], char *buffer, size_t capacity, size_t *length)
{
	static const char *modeNames[AUTO_RUN_CONFIG_SLOT_COUNT] = {"DISTANCE", "SLIP", "PATH", "SHORTCUT"};
	char text[AUTO_RUN_CONFIG_TEXT_CAPACITY];
	size_t used = 0U;

	if (modes == NULL || buffer == NULL || length == NULL)
	{
		return false;
	}
	for (unsigned int slot = 0U; slot < AUTO_RUN_CONFIG_SLOT_COUNT; slot++)
	{
		const char *name = NULL;
		switch (modes[slot])
		{
		case AUTO_RUN_MODE_DISTANCE: name = modeNames[0]; break;
		case AUTO_RUN_MODE_SLIP: name = modeNames[1]; break;
		case AUTO_RUN_MODE_PATH: name = modeNames[2]; break;
		case AUTO_RUN_MODE_SHORTCUT: name = modeNames[3]; break;
		case AUTO_RUN_MODE_PATH_CURVE: name = "PATH_CURVE"; break;
		case AUTO_RUN_MODE_SHORTCUT_CURVE: name = "SHORTCUT_CURVE"; break;
		default: return false;
		}
		if (modes[slot] == AUTO_RUN_MODE_SLIP &&
			(slot == 0U || modes[slot - 1U] != AUTO_RUN_MODE_DISTANCE))
		{
			return false;
		}
		const AutoRunSpeedSet speedSet = (speedSets != NULL) ? speedSets[slot] : AUTO_RUN_SPEED_SET_SCREEN;
		if (speedSet != AUTO_RUN_SPEED_SET_SCREEN && !isPathMode(modes[slot]))
		{
			return false;
		}
		int written;
		if (speedSet == AUTO_RUN_SPEED_SET_PATH || speedSet == AUTO_RUN_SPEED_SET_MAX)
			written = snprintf(text + used, sizeof(text) - used, "%u,%s,%s\n", slot + 2U, name, autoRunSpeedSetName(speedSet));
		else if (speedSet == AUTO_RUN_SPEED_SET_SCREEN)
			written = snprintf(text + used, sizeof(text) - used, "%u,%s\n", slot + 2U, name);
		else
			return false;
		if (written < 0 || (size_t)written >= sizeof(text) - used)
		{
			return false;
		}
		used += (size_t)written;
	}
	if (capacity <= used)
	{
		return false;
	}
	memcpy(buffer, text, used + 1U);
	*length = used;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunLoadConfig
// 処理概要     設定を読み込み、不正・欠落時は既定値でファイル全体を修復する
// 引数         state: オートスタート状態, readConfig: 読込関数, writeConfig: 書込関数, context: I/O状態
// 戻り値       設定利用可能、修復失敗、またはSD読込エラー
/////////////////////////////////////////////////////////////////////
AutoRunConfigLoadResult autoRunLoadConfig(AutoRunState *state, AutoRunConfigRead readConfig, AutoRunConfigWrite writeConfig, void *context)
{
	char text[AUTO_RUN_CONFIG_TEXT_CAPACITY];
	AutoRunMode modes[AUTO_RUN_CONFIG_SLOT_COUNT];
	AutoRunSpeedSet speedSets[AUTO_RUN_CONFIG_SLOT_COUNT];
	size_t length = 0U;
	AutoRunConfigReadResult readResult;

	if (state == NULL)
	{
		return AUTO_RUN_CONFIG_LOAD_IO_ERROR;
	}
	state->configReady = false;
	readResult = (readConfig != NULL) ? readConfig(context, text, sizeof(text), &length) : AUTO_RUN_CONFIG_READ_IO_ERROR;
	if (readResult == AUTO_RUN_CONFIG_READ_IO_ERROR)
	{
		resetSeriesState(state);
		return AUTO_RUN_CONFIG_LOAD_IO_ERROR;
	}
	if (readResult != AUTO_RUN_CONFIG_READ_MISSING && readResult != AUTO_RUN_CONFIG_READ_INVALID &&
		readResult != AUTO_RUN_CONFIG_READ_SUCCESS)
	{
		resetSeriesState(state);
		return AUTO_RUN_CONFIG_LOAD_IO_ERROR;
	}
	if (readResult == AUTO_RUN_CONFIG_READ_SUCCESS)
	{
		if (length >= sizeof(text))
		{
			readResult = AUTO_RUN_CONFIG_READ_INVALID;
		}
		else if (memchr(text, '\0', length) != NULL)
		{
			readResult = AUTO_RUN_CONFIG_READ_INVALID;
		}
		else
		{
			text[length] = '\0';
			if (autoRunParseConfig(text, modes, speedSets))
			{
				memcpy(state->modeByRun, modes, sizeof(modes));
				memcpy(state->speedSetByRun, speedSets, sizeof(speedSets));
				state->configReady = true;
				resetSeriesState(state);
				return AUTO_RUN_CONFIG_LOAD_READY;
			}
			readResult = AUTO_RUN_CONFIG_READ_INVALID;
		}
	}
	if (readResult == AUTO_RUN_CONFIG_READ_IO_ERROR)
	{
		resetSeriesState(state);
		return AUTO_RUN_CONFIG_LOAD_IO_ERROR;
	}

	autoRunSetDefaults(modes);
	for (unsigned int slot = 0U; slot < AUTO_RUN_CONFIG_SLOT_COUNT; slot++)
	{
		speedSets[slot] = AUTO_RUN_SPEED_SET_SCREEN; // 既定値は速度群を指定しない
	}
	memcpy(state->modeByRun, modes, sizeof(modes));
	memcpy(state->speedSetByRun, speedSets, sizeof(speedSets));
	if (writeConfig == NULL ||
		!autoRunFormatConfig(modes, speedSets, text, sizeof(text), &length) ||
		!writeConfig(context, text, length))
	{
		resetSeriesState(state);
		return AUTO_RUN_CONFIG_LOAD_REPAIR_FAILED;
	}
	state->configReady = true;
	resetSeriesState(state);
	return AUTO_RUN_CONFIG_LOAD_READY;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunModeName
// 処理概要     方式列挙値に対応するログ用文字列を取得する
// 引数         mode: 走行方式
// 戻り値       方式名文字列
/////////////////////////////////////////////////////////////////////
const char *autoRunModeName(AutoRunMode mode)
{
	switch (mode)
	{
	case AUTO_RUN_MODE_PRIMARY: return "PRIMARY";
	case AUTO_RUN_MODE_DISTANCE: return "DISTANCE";
	case AUTO_RUN_MODE_SLIP: return "SLIP";
	case AUTO_RUN_MODE_PATH: return "PATH";
	case AUTO_RUN_MODE_SHORTCUT: return "SHORTCUT";
	case AUTO_RUN_MODE_PATH_CURVE: return "PATH_CURVE";
	case AUTO_RUN_MODE_SHORTCUT_CURVE: return "SHORTCUT_CURVE";
	default: return "INVALID";
	}
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunSpeedSetName
// 処理概要     速度群指定に対応する設定ファイル・ログ用文字列を取得する
// 引数         speedSet: 速度群指定
// 戻り値       速度群名文字列（PATH、MAX、SCREEN）
/////////////////////////////////////////////////////////////////////
const char *autoRunSpeedSetName(AutoRunSpeedSet speedSet)
{
	switch (speedSet)
	{
	case AUTO_RUN_SPEED_SET_PATH: return "PATH";
	case AUTO_RUN_SPEED_SET_MAX: return "MAX";
	case AUTO_RUN_SPEED_SET_SCREEN: return "SCREEN";
	default: return "INVALID";
	}
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunBeginSeries
// 処理概要     オートスタート5走分のログ参照状態を初期化する
// 引数         state: オートスタート状態
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void autoRunBeginSeries(AutoRunState *state)
{
	if (state == NULL)
	{
		return;
	}
	++autoRunSeriesEpoch;
	resetSeriesState(state);
	state->seriesActive = state->configReady;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunAbortSeries
// 処理概要     オートスタート系列のログ参照状態を破棄する
// 引数         state: オートスタート状態
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void autoRunAbortSeries(AutoRunState *state)
{
	if (state != NULL)
	{
		++autoRunSeriesEpoch;
		resetSeriesState(state);
	}
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunPrepareRun
// 処理概要     走行番号に応じた方式と一次・スリップ参照ログを明示的に選ぶ
// 引数         state: オートスタート状態, runNumber: 走行番号, plan: 実行計画格納先
// 戻り値       true: 実行可能 false: 設定または必要ログが不正
/////////////////////////////////////////////////////////////////////
bool autoRunPrepareRun(AutoRunState *state, uint8_t runNumber, AutoRunPlan *plan)
{
	AutoRunPlan prepared = {0U, AUTO_RUN_MODE_INVALID, 0, 0, AUTO_RUN_SPEED_SET_SCREEN};
	bool consumesSlot = false;

	if (state == NULL || plan == NULL || !state->configReady || runNumber < 1U || runNumber > 5U)
	{
		return false;
	}
	if (runNumber == 1U)
	{
		if (!state->seriesActive)
		{
			autoRunBeginSeries(state);
		}
		prepared.requestedMode = AUTO_RUN_MODE_PRIMARY;
	}
	else if (!state->seriesActive)
	{
		return false;
	}
	else if (state->firstLogNumber <= 0)
	{
		// 一次走行が緊急停止して帰還した場合は、正常終了した一次ログができるまで一次をやり直す。
		prepared.requestedMode = AUTO_RUN_MODE_PRIMARY;
	}
	else
	{
		if (state->previousLogNumber <= 0 || state->nextSlot >= AUTO_RUN_CONFIG_SLOT_COUNT)
		{
			return false;
		}
		prepared.requestedMode = state->modeByRun[state->nextSlot];
		prepared.speedSet = state->speedSetByRun[state->nextSlot];
		prepared.primaryLogNumber = state->firstLogNumber;
		consumesSlot = true;
		if (prepared.requestedMode == AUTO_RUN_MODE_SLIP)
		{
			if (state->previousMode == AUTO_RUN_MODE_DISTANCE)
			{
				prepared.slipSourceLogNumber = state->previousLogNumber;
			}
			else
			{
				// 直前のDISTANCEが緊急停止した場合は、SLIPの前にDISTANCEをやり直す。SLIPは次走へ残す。
				prepared.requestedMode = AUTO_RUN_MODE_DISTANCE;
				prepared.speedSet = AUTO_RUN_SPEED_SET_SCREEN; // DISTANCEは画面のDISTANCE群を使う。PATH系の速度群指定は使わない
				consumesSlot = false;
			}
		}
	}
	prepared.runNumber = runNumber;
	*plan = prepared;
	state->currentRunNumber = runNumber;
	state->currentMode = prepared.requestedMode;
	state->currentSpeedSet = prepared.speedSet;
	state->currentPrimaryLogNumber = prepared.primaryLogNumber;
	state->slipSourceLogNumber = prepared.slipSourceLogNumber;
	state->currentConsumesSlot = consumesSlot;
	state->currentPlanValid = true;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunCompleteRun
// 処理概要     正常終了して保存された走行だけを次走の参照元に登録する
// 引数         state: オートスタート状態, plan: 実行計画, savedLogNumber: 保存ログ番号, normalEnd: 正常終了, logSaved: 保存成功
// 戻り値       true: 次走の準備可能 false: 次走を停止すべき
/////////////////////////////////////////////////////////////////////
bool autoRunCompleteRun(AutoRunState *state, const AutoRunPlan *plan, int16_t savedLogNumber, bool normalEnd, bool logSaved)
{
	if (state == NULL || plan == NULL || !state->currentPlanValid ||
		plan->runNumber != state->currentRunNumber || plan->requestedMode != state->currentMode ||
		!normalEnd || !logSaved || savedLogNumber <= 0)
	{
		return false;
	}
	if (plan->requestedMode == AUTO_RUN_MODE_PRIMARY)
	{
		state->firstLogNumber = savedLogNumber;
		state->previousMode = AUTO_RUN_MODE_PRIMARY;
	}
	else
	{
		state->previousMode = plan->requestedMode;
	}
	if (state->currentConsumesSlot) state->nextSlot++;
	state->previousLogNumber = savedLogNumber;
	state->currentPlanValid = false;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunFailRun
// 処理概要     緊急停止後に自動帰還した走行を終え、次走へ進める。参照元には登録しない
// 引数         state: オートスタート状態, plan: 実行計画
// 戻り値       true: 次走の準備可能 false: 系列を中止すべき
/////////////////////////////////////////////////////////////////////
bool autoRunFailRun(AutoRunState *state, const AutoRunPlan *plan)
{
	if (state == NULL || plan == NULL || !state->seriesActive || !state->currentPlanValid ||
		plan->runNumber != state->currentRunNumber || plan->requestedMode != state->currentMode)
	{
		return false;
	}
	// 設定どおりの方式は失敗しても消費し、次走は次の方式へ進む。
	if (state->currentConsumesSlot) state->nextSlot++;
	// 緊急停止したDISTANCEを後続のSLIPの元にしない。
	state->previousMode = AUTO_RUN_MODE_INVALID;
	state->currentPlanValid = false;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunPrimaryLogForHeader
// 処理概要     ログヘッダへ記録する一次走行ログ番号を取得する
// 引数         state: オートスタート状態, currentLogNumber: 1走目の保存番号
// 戻り値       参照する一次ログ番号。不正時は0
/////////////////////////////////////////////////////////////////////
int16_t autoRunPrimaryLogForHeader(const AutoRunState *state, int16_t currentLogNumber)
{
	if (state == NULL || !state->currentPlanValid || state->currentMode == AUTO_RUN_MODE_INVALID)
	{
		return 0;
	}
	if (state->currentMode == AUTO_RUN_MODE_PRIMARY)
	{
		return currentLogNumber;
	}
	return state->currentPrimaryLogNumber;
}


/////////////////////////////////////////////////////////////////////
// モジュール名 autoRunSeriesGeneration
// 処理概要     経路キャッシュを系列開始・中止で失効させる世代を取得する
// 引数         なし
// 戻り値       系列の世代
/////////////////////////////////////////////////////////////////////
uint32_t autoRunSeriesGeneration(void) { return autoRunSeriesEpoch; }
