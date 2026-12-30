#ifndef SDCARD_H_
#define SDCARD_H_
//====================================//
// インクルード
//====================================//
#include <stdbool.h>
#include "autoRun.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

bool logPrepareBinaryStorage(void);
bool logRecoveryIsReady(void);
bool logHasIncompleteTemp(void);
//====================================//
// シンボル定義
//====================================//
#include "log_schema.h" // フィールド順とレコードサイズを定義。

#define BUFFER_SIZE_LOG 2048U
#define LOG_SIZE LOG_RECORD_SIZE_BYTES // 最大レコードサイズ[B]。実ファイル長・I/Oは走行別スキーマのrecordBytesを使う。

#define BUFFER_SIZE_MARKER 500
#define FILENUMBER_NUM 1000		// ログファイルナンバーの上限
#define FILENUMBER_ALARM 50	// 書き込み不備を警告する数

//====================================//
// 調整パラメータ
//====================================//
#define LOG_TEMP_PREALLOC_BYTES (3UL * 1024UL * 1024UL) // 走行前に一時ログへ連続領域を事前確保する容量[byte]。60mのPATH系は約2.2MB。
#define LOG_DISTANCE_MM 5U // ログ取得の目標距離間隔[mm]。

// 保存先・ファイル名。
#define PATH_SETTING "./setting/"
#define FILENAME_LOGNUMBER "lognum"	// 保存ログ番号ファイル名(拡張子なし)
#define FILENAME_AUTORUN "./setting/auto_run.txt"

//====================================//
// グローバル変数の宣言、定義
//====================================//
extern int16_t fileNumbers[1000],fileIndexLog, endFileIndex;
extern uint8_t cntLog;
extern int32_t encLog;
extern bool logOverflow;     // ログバッファ上限超過フラグ
extern bool markerOverflow;  // マーカーバッファ上限超過フラグ
extern bool getFileNumbersError; // getFileNumbersでエラーが発生した際のフラグ
extern volatile uint32_t dbg_overflow;
//====================================//
// プロトタイプ宣言
//====================================//
// MicroSD
bool insertSD(void);
bool initMicroSD(void);
void readImuTempCompensation(void);
AutoRunConfigLoadResult readAutoRunSettings(void);
bool readCourseReturnSetting(void);
bool saveCourseReturnSetting(bool enabled);
void endTempFile(void);
bool endLog(void);
bool logLastPrimaryRouteValid(void);
uint8_t logLastPrimaryRouteReason(void);
void initLog(void);
// スキーマ順で1レコードを書き込む。
bool writeLogBufferPuts(void);
void writeLogPuts(void);
void send8bit(uint8_t data);
void send16bit(uint16_t data);
void send32bit(uint32_t data);
int16_t getFileNumbers(void);
int16_t getLastLogNumber(void);
void setLogHeaderStr(char *name, int32_t value);
void setLogHeaderStrF(char *name, float value);
void setLogHeaderStrS(char *name, const char *value);
void createDir(char *dirName);
bool sd_fatfs_lock(uint32_t timeout_ms);
void sd_fatfs_unlock(void);
bool sd_fatfs_is_locked(void);
// Caller owns the FatFs lock after the log writer has closed and drained.
uint8_t *sd_log_transfer_workspace(size_t *bytes);
bool sd_fatfs_try_lock(void);
void sd_set_analysis_active(bool active);
bool sd_is_analysis_active(void);
// 部分読込した設定の欠落・範囲外項目を既定値で補修する。
bool sdRepairSparseSettings(int *values, const bool *present, const int *defaults,
    const int *minimums, const int *maximums, size_t count);
#endif // SDCARD_H_
