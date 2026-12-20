#ifndef AUTORUN_H_
#define AUTORUN_H_

//====================================//
// インクルード
//====================================//
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AUTO_RUN_CONFIG_SLOT_COUNT 4U
#define AUTO_RUN_CONFIG_TEXT_CAPACITY 192U // auto_run.txtの読込上限[B]（終端を含む）。速度群指定付き4行と空白の余裕を含む

typedef enum
{
	AUTO_RUN_MODE_PRIMARY = 0,
	AUTO_RUN_MODE_DISTANCE,
	AUTO_RUN_MODE_SLIP,
	AUTO_RUN_MODE_PATH,
	AUTO_RUN_MODE_SHORTCUT,
	AUTO_RUN_MODE_PATH_CURVE,
	AUTO_RUN_MODE_SHORTCUT_CURVE,
	AUTO_RUN_MODE_INVALID
} AutoRunMode;

// PATH系の走行で使う速度群。auto_run.txtの3番目の項目で走ごとに指定する
typedef enum
{
	AUTO_RUN_SPEED_SET_SCREEN = 0, // 指定なし。速度設定画面のPATH SETに従う
	AUTO_RUN_SPEED_SET_PATH,       // PATH群
	AUTO_RUN_SPEED_SET_MAX         // PATH系最高速度群
} AutoRunSpeedSet;

typedef struct
{
	AutoRunMode modeByRun[AUTO_RUN_CONFIG_SLOT_COUNT];
	AutoRunSpeedSet speedSetByRun[AUTO_RUN_CONFIG_SLOT_COUNT]; // 2～5走目の速度群指定
	bool configReady;
	bool seriesActive;
	bool currentPlanValid;
	uint8_t currentRunNumber;
	AutoRunMode previousMode;
	AutoRunMode currentMode;
	AutoRunSpeedSet currentSpeedSet; // 現在の走行の速度群指定。PATH系以外はSCREEN
	int16_t firstLogNumber;
	int16_t previousLogNumber;
	int16_t slipSourceLogNumber;
	int16_t currentPrimaryLogNumber;
	uint8_t nextSlot;          // 次に使うmodeByRunの位置。正常終了または緊急停止で消費する
	bool currentConsumesSlot;  // 現在の走行がmodeByRunの方式か。一次や代替DISTANCEのやり直しはfalse
} AutoRunState;

typedef struct
{
	uint8_t runNumber;
	AutoRunMode requestedMode;
	int16_t primaryLogNumber;
	int16_t slipSourceLogNumber;
	AutoRunSpeedSet speedSet; // PATH系の速度群指定。PATH系以外はSCREEN
} AutoRunPlan;

typedef enum
{
	// 設定ファイル読込コールバックの結果
	AUTO_RUN_CONFIG_READ_SUCCESS = 0,
	AUTO_RUN_CONFIG_READ_MISSING,
	AUTO_RUN_CONFIG_READ_INVALID,
	AUTO_RUN_CONFIG_READ_IO_ERROR
} AutoRunConfigReadResult;

typedef enum
{
	// 設定ロード処理の最終結果
	AUTO_RUN_CONFIG_LOAD_READY = 0,
	AUTO_RUN_CONFIG_LOAD_REPAIR_FAILED,
	AUTO_RUN_CONFIG_LOAD_IO_ERROR
} AutoRunConfigLoadResult;

typedef AutoRunConfigReadResult (*AutoRunConfigRead)(void *context, char *buffer, size_t capacity, size_t *length);
typedef bool (*AutoRunConfigWrite)(void *context, const char *text, size_t length);

//====================================//
// グローバル変数の宣言、定義
//====================================//
extern AutoRunState autoRunState;

//====================================//
// プロトタイプ宣言
//====================================//
void autoRunSetDefaults(AutoRunMode modes[AUTO_RUN_CONFIG_SLOT_COUNT]);
bool autoRunParseConfig(const char *text, AutoRunMode modes[AUTO_RUN_CONFIG_SLOT_COUNT],
	AutoRunSpeedSet speedSets[AUTO_RUN_CONFIG_SLOT_COUNT]);
bool autoRunFormatConfig(const AutoRunMode modes[AUTO_RUN_CONFIG_SLOT_COUNT],
	const AutoRunSpeedSet speedSets[AUTO_RUN_CONFIG_SLOT_COUNT], char *buffer, size_t capacity, size_t *length);
AutoRunConfigLoadResult autoRunLoadConfig(AutoRunState *state, AutoRunConfigRead readConfig, AutoRunConfigWrite writeConfig, void *context);
const char *autoRunModeName(AutoRunMode mode);
const char *autoRunSpeedSetName(AutoRunSpeedSet speedSet);
uint32_t autoRunSeriesGeneration(void);
void autoRunBeginSeries(AutoRunState *state);
void autoRunAbortSeries(AutoRunState *state);
bool autoRunPrepareRun(AutoRunState *state, uint8_t runNumber, AutoRunPlan *plan);
bool autoRunCompleteRun(AutoRunState *state, const AutoRunPlan *plan, int16_t savedLogNumber, bool normalEnd, bool logSaved);
bool autoRunFailRun(AutoRunState *state, const AutoRunPlan *plan);
int16_t autoRunPrimaryLogForHeader(const AutoRunState *state, int16_t currentLogNumber);

#endif // AUTORUN_H_
