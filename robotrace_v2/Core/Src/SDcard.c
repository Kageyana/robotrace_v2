//====================================//
// インクルード
//====================================//
#include "SDcard.h"
#include "main.h"
#include "logStorageInternal.h"
#include "logSource.h"
#include "autoRun.h"
#include "logBinary.h"
#include "courseAnalysis.h"
#include "courseReturn.h"
#include "firmware_version.h"
#include "IMU.h"
#include "calibrationConstants.h"
#include "lineSensor.h"
#include "logPerformance.h"
#include "logTransfer.h"
#include "markerSensor.h"
#include "pathFollower.h"
#include "pathSlip.h"
#include "sd_functions.h"
#include "stdio.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <limits.h>
//====================================//
// グローバル変数の宣言、定義
//====================================//
#define FILENAME_COURSE_RETURN PATH_SETTING "course_return.txt"

// MicroSD
FIL fil_W;
FIL fil_R;

// ログヘッダー
// 走行ごとのメタデータを保存・検証する共通領域。
char columnTitle[LOG_COLUMN_TITLE_BUFFER_SIZE] = "";

// ログバッファ
// Log buffers

_Static_assert(BUFFER_SIZE_LOG == LOG_BUFFER_SIZE_BYTES, "log buffer size mismatch");
_Static_assert((BUFFER_SIZE_LOG % LOG_BUFFER_SECTOR_SIZE_BYTES) == 0U, "log buffer must be sector aligned");
_Static_assert(LOG_RECORD_SIZE_BYTES <= LOG_BUFFER_SIZE_BYTES, "log record must fit in one log buffer");
_Static_assert(SLIP_LAT_CANDIDATE_LPF_COEF == IMU_ALPHA_LPF_COEF,
    "lateral candidate LPF must match the applied angular acceleration LPF");
// 列定義はFlashへ一度だけ生成し、停止時に記録部とメタデータの間へ保存する。
#define LOG_SCHEMA_STORED(type, name, fmt, expr) "S," #type "," #name "," fmt "\n"
#define LOG_SCHEMA_DERIVED(type, name, fmt, expr) "D," #type "," #name "," fmt "\n"
const char logSchemaText[LOG_SCHEMA_TEXT_BYTES + 1U] = LOG_FIELD_LIST(LOG_SCHEMA_STORED, LOG_SCHEMA_DERIVED);
const char logLineSchemaText[LOG_LINE_SCHEMA_TEXT_BYTES + 1U] = LOG_FIELD_LIST_LINE(LOG_SCHEMA_STORED, LOG_SCHEMA_DERIVED);
#undef LOG_SCHEMA_STORED
#undef LOG_SCHEMA_DERIVED
const LogStorageSchema logPathSchema = {logSchemaText, LOG_SCHEMA_TEXT_BYTES,
	LOG_RECORD_SIZE_BYTES, LOG_BINARY_COLUMNS, false};
const LogStorageSchema logLineSchema = {logLineSchemaText, LOG_LINE_SCHEMA_TEXT_BYTES,
	LOG_LINE_RECORD_SIZE_BYTES, LOG_LINE_BINARY_COLUMNS, true};
static const LogStorageSchema *runLogSchema = &logPathSchema;
static uint8_t runLogMode;
// ログ書込キューの状態は、このファイル内だけで保持・更新する。
typedef struct
{
	uint8_t (*buffers)[LOG_BUFFER_SIZE_BYTES];
	uint8_t *activeBuffer;
	uint8_t *reservedBuffer;
	uint32_t activeLength;
	uint32_t activeIndex;		// 記入中のバッファ番号。番号順に一巡して使う
	uint32_t flushIndex;		// 次にSDへ書くバッファ番号。書込側だけが進める
	volatile uint32_t queued;	// 書き込み中と書き込み待ちの本数
	volatile bool overflow;
	volatile bool writeFailed;
	bool recordFailed;
} LogBufferWriter;

static LogBufferWriter logBufferWriter;

// 走行中のSD書込の計測値。保存できた走行はbinのヘッダへ残し、失敗した走行はRAMから読む。
#define LOG_WRITE_STATS_VERSION 1U
typedef struct
{
	uint32_t version;
	uint32_t writeMaxMs;	// 1回のf_writeの最長時間[ms]
	uint32_t writeMaxAtMs;	// 最長だったf_writeを始めた走行時刻[ms]
	uint32_t taskGapMaxMs;	// 記録中の書込処理の最大間隔[ms]。f_writeの間は除き、メインループの遅れを表す
	uint32_t queueMax;		// 書き込み待ちの最大本数
	uint32_t overflowAtMs;	// 空きがなくなった走行時刻[ms]。0はあふれなし
} LogWriteStats;
_Static_assert(LOG_BINARY_WRITE_STATS_OFFSET + sizeof(LogWriteStats) <= LOG_BINARY_HEADER_BYTES, "write stats must fit in the log header");
static volatile LogWriteStats logWriteStats;
static uint32_t logWriteTaskTick;		// 直前の書込処理を終えた時刻[ms]
static bool logWriteTaskTickValid;

LogIoMemory logIoMemory;
#define logBuffers (logIoMemory.logging)
_Static_assert(sizeof(logIoMemory) == 12288U, "shared log I/O memory must remain 12 KiB");
#if ROBOTRACE_LOG_PERFORMANCE
volatile LogPerformanceStats logPerformanceStats;
#endif


uint16_t cntSend = 0;
uint16_t logValIndex = 0;
bool logOverflow = false;
bool markerOverflow = false;
volatile uint32_t dbg_overflow = 0;

int16_t fileNumbers[FILENUMBER_NUM];
static uint16_t logFileNumber = 0; // log file number sequence
int16_t fileIndexLog = 0; // 現在使用しているログ番号
int16_t endFileIndex = 0; // ログの最終番号

// カウンタ
uint8_t cntLog = 0;
int32_t encLog = 0;
bool getFileNumbersError = false; // getFileNumbersでエラーが発生した際のフラグ

static volatile bool sd_fatfs_locked = false;
static volatile bool sd_analysis_active = false;
static bool logRecoveryReady = true;
static bool logTempWarning = false;
static bool logTempOpen = false;
static uint32_t savedDataCrc = 0U;
static bool lastRunSaved = false;
static bool lastPrimaryRouteValid = false;
static bool runImuCalibrationValid = false;
static uint16_t runImuCalibrationSamples = 0U;
static uint16_t runImuCalibrationReadErrors = 0U;
// 校正完了後、走行開始時点の値を保持し、後続走行の再校正から分離する。
static uint16_t runLineSensorMax[NUM_SENSORS];
static uint16_t runLineSensorMin[NUM_SENSORS];
static bool runLineSensorCalibrationValid = false;
// ログ用に走行開始時の実設定値を保持し、停止後の設定変更を混入させない。
static ShortcutSettings runShortcutSettings;
// 手動走行の開始時点で固定した計画元。停止後の解析番号変更をログへ混入させない。
static int16_t runPrimaryLogNumber = 0;
static int16_t runSlipSourceLogNumber = 0;

static PrimaryRouteValidation primaryRouteValidation = {false, false, false, 0, 0, 0.0F, 1U};

//====================================//
// プロトタイプ宣言
//====================================//

// スキーマ関連のヘルパー宣言。
static void logSendFloat(float value);

static bool readSavedLogNumber(int16_t *outNumber);
static void writeSavedLogNumber(int16_t fileNumber);
static int16_t calcNextLogNumber(void);
static void setLogHeaderStrFPrecision(char *name, float value, unsigned precision);
static bool logPatchPathXY(const LogBinaryHeader *header);

//====================================//
// ログバッファの内部処理
//====================================//
/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterInit
// 処理概要     整列ログバッファとキュー状態を初期化する
// 引数         writer: ログバッファ状態
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static inline void logBufferWriterInit(
	LogBufferWriter *writer, uint8_t buffers[][LOG_BUFFER_SIZE_BYTES])
{
	writer->buffers = buffers;
	writer->activeBuffer = writer->buffers[0];
	writer->reservedBuffer = NULL;
	writer->activeLength = 0U;
	writer->activeIndex = 0U;
	writer->flushIndex = 0U;
	writer->queued = 0U;
	writer->overflow = false;
	writer->writeFailed = false;
	writer->recordFailed = false;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterFindFreeBuffer
// 処理概要     記入中の次の番号が、書き込み中・書き込み待ちでなければ返す
// 引数         writer: ログバッファ状態
// 戻り値       空きバッファ。空きがない場合はNULL
/////////////////////////////////////////////////////////////////////
static inline uint8_t *logBufferWriterFindFreeBuffer(LogBufferWriter *writer)
{
	if (writer->queued >= LOG_BUFFER_COUNT - 1U) return NULL;
	return writer->buffers[(writer->activeIndex + 1U) % LOG_BUFFER_COUNT];
}

static inline bool logBufferWriterRotateFullBuffer(LogBufferWriter *writer);

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterBeginRecord
// 処理概要     満杯バッファを切り替え、境界をまたぐレコードの空きを事前確保する
// 引数         writer: ログバッファ状態 / recordLength: レコード長[B]
// 戻り値       true: 書き込み可能 / false: 書き込み失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterBeginRecord(LogBufferWriter *writer, uint32_t recordLength)
{
	if (writer->writeFailed || writer->overflow || recordLength == 0U ||
		recordLength > LOG_BUFFER_SIZE_BYTES || writer->activeLength > LOG_BUFFER_SIZE_BYTES)
	{
		return false;
	}

	writer->recordFailed = false;
	writer->reservedBuffer = NULL;
	if (writer->activeLength == LOG_BUFFER_SIZE_BYTES)
	{
		writer->reservedBuffer = logBufferWriterFindFreeBuffer(writer);
		if (writer->reservedBuffer == NULL || !logBufferWriterRotateFullBuffer(writer))
		{
			writer->overflow = true;
			writer->reservedBuffer = NULL;
			return false;
		}
	}

	uint32_t available = LOG_BUFFER_SIZE_BYTES - writer->activeLength;
	if (recordLength > available)
	{
		writer->reservedBuffer = logBufferWriterFindFreeBuffer(writer);
		if (writer->reservedBuffer == NULL)
		{
			writer->overflow = true;
			return false;
		}
	}
	else if (recordLength == available)
	{
		// 満杯時に即時切替できるよう空きがあれば確保する。空きがなくても記録は受け付ける。
		writer->reservedBuffer = logBufferWriterFindFreeBuffer(writer);
	}
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterRotateFullBuffer
// 処理概要     満杯のバッファを待ち行列へ渡して空きバッファへ切り替える
// 引数         writer: ログバッファ状態
// 戻り値       true: 切替成功 / false: 切替失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterRotateFullBuffer(LogBufferWriter *writer)
{
	if (writer->reservedBuffer == NULL || writer->activeLength != LOG_BUFFER_SIZE_BYTES ||
		writer->queued >= LOG_BUFFER_COUNT - 1U)
	{
		writer->overflow = true;
		writer->recordFailed = true;
		return false;
	}

	writer->queued++;
	writer->activeIndex = (writer->activeIndex + 1U) % LOG_BUFFER_COUNT;
	writer->activeBuffer = writer->reservedBuffer;
	writer->reservedBuffer = NULL;
	writer->activeLength = 0U;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterAppendBytes
// 処理概要     バイト列をバッファ境界で分割して格納する
// 引数         writer: ログバッファ状態 / data: 格納データ / length: データ長[B]
// 戻り値       true: 格納成功 / false: 格納失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterAppendBytes(LogBufferWriter *writer, const uint8_t *data, size_t length)
{
	while (length > 0U)
	{
		if (writer->activeLength == LOG_BUFFER_SIZE_BYTES &&
			(writer->reservedBuffer == NULL || !logBufferWriterRotateFullBuffer(writer)))
		{
			writer->recordFailed = true;
			return false;
		}

		uint32_t available = LOG_BUFFER_SIZE_BYTES - writer->activeLength;
		size_t chunkLength = (length < available) ? length : available;
		memcpy(writer->activeBuffer + writer->activeLength, data, chunkLength);
		writer->activeLength += (uint32_t)chunkLength;
		data += chunkLength;
		length -= chunkLength;

		if (writer->activeLength == LOG_BUFFER_SIZE_BYTES && writer->reservedBuffer != NULL &&
			!logBufferWriterRotateFullBuffer(writer))
		{
			writer->recordFailed = true;
			return false;
		}
	}
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterEndRecord
// 処理概要     レコードの格納完了状態を確認する
// 引数         writer: ログバッファ状態
// 戻り値       true: レコード全体を格納 / false: 格納失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterEndRecord(LogBufferWriter *writer)
{
	bool complete = writer->reservedBuffer == NULL && !writer->recordFailed;
	if (!complete)
	{
		writer->reservedBuffer = NULL;
		writer->overflow = true;
	}
	writer->recordFailed = false;
	return complete;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterAppendU8
// 処理概要     8bit値をログバッファへ格納する
// 引数         writer: ログバッファ状態 / value: 格納値
// 戻り値       true: 格納成功 / false: 格納失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterAppendU8(LogBufferWriter *writer, uint8_t value)
{
	if (writer->activeLength < LOG_BUFFER_SIZE_BYTES)
	{
		writer->activeBuffer[writer->activeLength++] = value;
		return (writer->activeLength != LOG_BUFFER_SIZE_BYTES || writer->reservedBuffer == NULL) ||
			logBufferWriterRotateFullBuffer(writer);
	}
	return logBufferWriterAppendBytes(writer, &value, sizeof(value));
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterAppendU16
// 処理概要     16bit値を従来のビッグエンディアン形式で格納する
// 引数         writer: ログバッファ状態 / value: 格納値
// 戻り値       true: 格納成功 / false: 格納失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterAppendU16(LogBufferWriter *writer, uint16_t value)
{
	if (writer->activeLength <= LOG_BUFFER_SIZE_BYTES - 2U)
	{
		writer->activeBuffer[writer->activeLength++] = (uint8_t)(value >> 8);
		writer->activeBuffer[writer->activeLength++] = (uint8_t)value;
		return (writer->activeLength != LOG_BUFFER_SIZE_BYTES || writer->reservedBuffer == NULL) ||
			logBufferWriterRotateFullBuffer(writer);
	}
	uint8_t bytes[2] = {(uint8_t)(value >> 8), (uint8_t)value};
	return logBufferWriterAppendBytes(writer, bytes, sizeof(bytes));
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterAppendU32
// 処理概要     32bit値を従来のビッグエンディアン形式で格納する
// 引数         writer: ログバッファ状態 / value: 格納値
// 戻り値       true: 格納成功 / false: 格納失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterAppendU32(LogBufferWriter *writer, uint32_t value)
{
	if (writer->activeLength <= LOG_BUFFER_SIZE_BYTES - 4U)
	{
		writer->activeBuffer[writer->activeLength++] = (uint8_t)(value >> 24);
		writer->activeBuffer[writer->activeLength++] = (uint8_t)(value >> 16);
		writer->activeBuffer[writer->activeLength++] = (uint8_t)(value >> 8);
		writer->activeBuffer[writer->activeLength++] = (uint8_t)value;
		return (writer->activeLength != LOG_BUFFER_SIZE_BYTES || writer->reservedBuffer == NULL) ||
			logBufferWriterRotateFullBuffer(writer);
	}
	uint8_t bytes[4] = {
		(uint8_t)(value >> 24), (uint8_t)(value >> 16), (uint8_t)(value >> 8), (uint8_t)value};
	return logBufferWriterAppendBytes(writer, bytes, sizeof(bytes));
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterWriteSucceeded
// 処理概要     FatFs書き込み結果を確認し、失敗時は待ち行列を破棄する
// 引数         writer: ログバッファ状態 / ioSucceeded: FatFs結果 / expectedLength: 要求長[B] / writtenLength: 書込長[B]
// 戻り値       true: 全量書き込み成功 / false: 書き込み失敗
/////////////////////////////////////////////////////////////////////
static inline bool logBufferWriterWriteSucceeded(
	LogBufferWriter *writer, bool ioSucceeded, uint32_t expectedLength, uint32_t writtenLength)
{
	if (ioSucceeded && writtenLength == expectedLength)
	{
		return true;
	}

	writer->writeFailed = true;
	writer->queued = 0U;
	writer->reservedBuffer = NULL;
	return false;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterCompleteWrite
// 処理概要     書き込み済みバッファを解放して次の番号へ進める
// 引数         writer: ログバッファ状態
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static inline void logBufferWriterCompleteWrite(LogBufferWriter *writer)
{
	if (writer->queued == 0U) return;
	writer->flushIndex = (writer->flushIndex + 1U) % LOG_BUFFER_COUNT;
	writer->queued--;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logBufferWriterPrepareFinalWrite
// 処理概要     残りの有効データを512 B境界までゼロ埋めする
// 引数         writer: ログバッファ状態
// 戻り値       書き込み長[B]。残データなしは0
/////////////////////////////////////////////////////////////////////
static inline uint32_t logBufferWriterPrepareFinalWrite(LogBufferWriter *writer)
{
	if (writer->activeLength == 0U)
	{
		return 0U;
	}

	uint32_t finalLength =
		(writer->activeLength + LOG_BUFFER_SECTOR_SIZE_BYTES - 1U) & ~(LOG_BUFFER_SECTOR_SIZE_BYTES - 1U);
	memset(writer->activeBuffer + writer->activeLength, 0, finalLength - writer->activeLength);
	return finalLength;
}

void readImuTempCompensation(void)
{
	const char fileName[] = PATH_SETTING "imu_temp.txt";
	char buffer[24] = {0};
	char *end = NULL;
	FIL file;
	UINT bytesRead = 0U;
	uint32_t fileSize = 0U;
	long coeffX1000000 = 0L;
	bool valid = false;

	IMU_SetTempCompensationCoefficient(0);
	if (f_open(&file, fileName, FA_OPEN_EXISTING | FA_READ) == FR_OK)
	{
		fileSize = (uint32_t)f_size(&file);
		if (fileSize > 0U && fileSize < sizeof(buffer) &&
			f_read(&file, buffer, (UINT)fileSize, &bytesRead) == FR_OK &&
			bytesRead == (UINT)fileSize)
		{
			buffer[bytesRead] = '\0';
			coeffX1000000 = strtol(buffer, &end, 10);
			valid = end != buffer && *end == '\0' &&
				coeffX1000000 >= IMU_TEMP_COEFF_MIN_X1000000 &&
				coeffX1000000 <= IMU_TEMP_COEFF_MAX_X1000000;
		}
		f_close(&file);
	}
	if (!valid)
	{
		coeffX1000000 = 0L;
		if (f_open(&file, fileName, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
		{
			f_printf(&file, "%ld", coeffX1000000);
			f_close(&file);
		}
	}
	IMU_SetTempCompensationCoefficient((int32_t)coeffX1000000);
}

/////////////////////////////////////////////////////////////////////
// モジュール名 readAutoRunConfigFile
// 処理概要     SDカードからオートスタート方式設定を読み込む
// 引数         context: 未使用, buffer: 読込先, capacity: 読込容量, length: 読込文字数
// 戻り値       読込成功、欠落、内容不正、またはI/Oエラー
/////////////////////////////////////////////////////////////////////
static AutoRunConfigReadResult readAutoRunConfigFile(void *context, char *buffer, size_t capacity, size_t *length)
{
	FIL file;
	FSIZE_t fileSize;
	UINT bytesRead = 0U;
	FRESULT result;
	FRESULT closeResult;
	(void)context;
	if (buffer == NULL || length == NULL || capacity < 2U)
	{
		return AUTO_RUN_CONFIG_READ_IO_ERROR;
	}
	result = f_open(&file, FILENAME_AUTORUN, FA_OPEN_EXISTING | FA_READ);
	if (result == FR_NO_FILE)
	{
		return AUTO_RUN_CONFIG_READ_MISSING;
	}
	if (result != FR_OK)
	{
		return AUTO_RUN_CONFIG_READ_IO_ERROR;
	}
	fileSize = f_size(&file);
	if (fileSize >= capacity)
	{
		closeResult = f_close(&file);
		return (closeResult == FR_OK) ? AUTO_RUN_CONFIG_READ_INVALID : AUTO_RUN_CONFIG_READ_IO_ERROR;
	}
	result = f_read(&file, buffer, (UINT)fileSize, &bytesRead);
	closeResult = f_close(&file);
	if (result != FR_OK || bytesRead != (UINT)fileSize || closeResult != FR_OK)
	{
		return AUTO_RUN_CONFIG_READ_IO_ERROR;
	}
	buffer[bytesRead] = '\0';
	*length = (size_t)bytesRead;
	return AUTO_RUN_CONFIG_READ_SUCCESS;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 writeAutoRunConfigFile
// 処理概要     SDカード上のオートスタート方式設定を全体置換で保存する
// 引数         context: 未使用, text: 保存内容, length: 保存文字数
// 戻り値       true: 保存成功 false: 書込または同期エラー
/////////////////////////////////////////////////////////////////////
static bool writeAutoRunConfigFile(void *context, const char *text, size_t length)
{
	FIL file;
	UINT bytesWritten = 0U;
	FRESULT result;
	(void)context;
	if (text == NULL || length > UINT_MAX || f_open(&file, FILENAME_AUTORUN, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
	{
		return false;
	}
	result = f_write(&file, text, (UINT)length, &bytesWritten);
	if (result == FR_OK && bytesWritten == (UINT)length)
	{
		result = f_sync(&file);
	}
	FRESULT closeResult = f_close(&file);
	return result == FR_OK && bytesWritten == (UINT)length && closeResult == FR_OK;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 readAutoRunSettings
// 処理概要     オートスタート方式設定を読み込み、欠落・不正時は既定順へ修復する
// 引数         なし
// 戻り値       設定利用可能、修復失敗、またはSD読込エラー
/////////////////////////////////////////////////////////////////////
AutoRunConfigLoadResult readAutoRunSettings(void)
{
	return autoRunLoadConfig(&autoRunState, readAutoRunConfigFile, writeAutoRunConfigFile, NULL);
}

/////////////////////////////////////////////////////////////////////
// モジュール名 writeCourseReturnSetting
// 処理概要     FatFsロックを保持した状態で自動帰還設定をASCIIの1バイトで保存する
// 引数         enabled: trueなら有効、falseなら無効
// 戻り値       true: 保存成功、false: I/Oエラーまたは書込不足
/////////////////////////////////////////////////////////////////////
static bool writeCourseReturnSetting(bool enabled)
{
	FIL file;
	const char value = enabled ? '1' : '0';
	UINT bytesWritten = 0U;
	if (f_open(&file, FILENAME_COURSE_RETURN, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return false;

	const FRESULT result = f_write(&file, &value, sizeof(value), &bytesWritten);
	const bool complete = result == FR_OK && bytesWritten == sizeof(value) && f_tell(&file) == sizeof(value);
	const FRESULT closeResult = f_close(&file); // 同期を含む
	return complete && closeResult == FR_OK;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 readCourseReturnSetting
// 処理概要     起動時に自動帰還設定を読み込み、欠落・不正値だけを既定値で修復する
// 引数         なし
// 戻り値       自動帰還の有効設定。利用できない場合は既定値
/////////////////////////////////////////////////////////////////////
bool readCourseReturnSetting(void)
{
	if (!sd_fatfs_try_lock()) return COURSE_RETURN_ENABLED_DEFAULT;

	FIL file;
	char value = '\0';
	bool enabled = COURSE_RETURN_ENABLED_DEFAULT;
	FRESULT result = f_open(&file, FILENAME_COURSE_RETURN, FA_OPEN_EXISTING | FA_READ);
	bool repair = result == FR_NO_FILE;
	if (result == FR_OK)
	{
		UINT bytesRead = 0U;
		const bool expectedSize = f_size(&file) == sizeof(value);
		if (expectedSize) result = f_read(&file, &value, sizeof(value), &bytesRead);
		const FRESULT closeResult = f_close(&file);
		if (closeResult == FR_OK && result == FR_OK && (!expectedSize || bytesRead == sizeof(value)))
		{
			const bool valid = expectedSize && (value == '0' || value == '1');
			if (valid) enabled = value == '1';
			repair = !valid;
		}
	}
	if (repair) (void)writeCourseReturnSetting(COURSE_RETURN_ENABLED_DEFAULT);
	sd_fatfs_unlock();
	return enabled;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 saveCourseReturnSetting
// 処理概要     発進前の設定画面から自動帰還設定をSDへ保存する
// 引数         enabled: trueなら有効、falseなら無効
// 戻り値       true: 保存成功、false: SD利用不可または保存失敗
/////////////////////////////////////////////////////////////////////
bool saveCourseReturnSetting(bool enabled)
{
	if (!initMSD || !insertSD() || !sd_fatfs_try_lock()) return false;

	const bool saved = writeCourseReturnSetting(enabled);
	sd_fatfs_unlock();
	return saved;
}


bool sd_fatfs_lock(uint32_t timeout_ms)
{
	if (timeout_ms == 0)
	{
		return sd_fatfs_try_lock();
	}

	uint32_t start = HAL_GetTick();
	while (sd_fatfs_locked)
	{
		if ((HAL_GetTick() - start) > timeout_ms)
		{
			return false;
		}
	}
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (sd_fatfs_locked)
	{
		__set_PRIMASK(primask);
		return false;
	}
	sd_fatfs_locked = true;
	__set_PRIMASK(primask);
	return true;
}

void sd_fatfs_unlock(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	sd_fatfs_locked = false;
	__set_PRIMASK(primask);
}

bool sd_fatfs_is_locked(void)
{
	return sd_fatfs_locked;
}

uint8_t *sd_log_transfer_workspace(size_t *bytes)
{
    if (bytes) *bytes = 0U;
    if (!bytes || !sd_fatfs_locked || sd_analysis_active || modeLOG || logTempOpen ||
        logBufferWriter.queued != 0U) return NULL;
    // Final close makes the old queue contents disposable until initLog().
    *bytes = sizeof(logIoMemory.patch);
    return logIoMemory.patch;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 sd_set_analysis_active
// 処理概要     解析中フラグを設定する
// 引数         active: true=解析中 / false=解析終了
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void sd_set_analysis_active(bool active)
{
	sd_analysis_active = active;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 sd_is_analysis_active
// 処理概要     解析中フラグを取得する
// 引数         なし
// 戻り値       true=解析中 / false=解析中ではない
/////////////////////////////////////////////////////////////////////
bool sd_is_analysis_active(void)
{
	return sd_analysis_active;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 sd_fatfs_try_lock
// 処理概要     FatFsロックをノンブロッキングで取得する
// 引数         なし
// 戻り値       true=取得成功 / false=取得失敗
/////////////////////////////////////////////////////////////////////
bool sd_fatfs_try_lock(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (sd_fatfs_locked)
	{
		__set_PRIMASK(primask);
		return false;
	}
	sd_fatfs_locked = true;
	__set_PRIMASK(primask);
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 insertSD
// 処理概要     SDカード挿入状況確認
// 引数         なし
// 戻り値       true:挿入されている false:未挿入
/////////////////////////////////////////////////////////////////////
bool insertSD(void)
{
	if (HAL_GPIO_ReadPin(SD_SW_GPIO_Port, SD_SW_Pin))
	{
		return true;
	}
	else
	{
		return false;
	}
}
/////////////////////////////////////////////////////////////////////
// モジュール名 initMicroSD
// 処理概要     SDカードの初期化
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
bool initMicroSD(void)
{
	FATFS *pfs;
	FRESULT fresult;		// f_write status
	DWORD fre_clust;
	uint32_t total, free_space;

	// SDcardをマウント
	fresult = sd_mount();
	if (fresult == FR_OK)
	{
		// マウント成功
		initMSD = true;
		printf("SD CARD mounted successfully...\r\n");

		// 空き容量を計算
		fresult = f_getfree("", &fre_clust, &pfs);	// cluster size
		if (fresult != FR_OK)
		{
			// 空き容量取得に失敗した場合はエラーメッセージを出力して終了
			initMSD = false;
			printf("error in getting SD CARD free space...\r\n");
			return false;
		}
		total = (uint32_t)((uint64_t)(pfs->n_fatent - 2U) * pfs->csize / 2U); // total capacity
		printf("SD_SIZE: \t%lu\r\n", total);
		free_space = (uint32_t)((uint64_t)fre_clust * pfs->csize / 2U); // empty capacity
		printf("SD free space: \t%lu\r\n", free_space);

		// ディレクトリを作成
		createDir("setting");
		createDir("plot");

		return true;
	}
	else
	{
		// マウント失敗
		initMSD = false;
		printf("error in mounting SD CARD...\r\n");
		return false;
	}
}
/////////////////////////////////////////////////////////////////////
// モジュール名 readSavedLogNumber
// 処理概要     保存済みログ番号ファイルを読み込み、取得できた番号を返す
// 引数         outNumber: 取得先ポインタ
// 戻り値       true: 読み込み成功 / false: ファイル無し・不正値・エラー
/////////////////////////////////////////////////////////////////////
static bool readSavedLogNumber(int16_t *outNumber)
{
	FRESULT fresult;
	FIL fil;
	char fileName[32] = PATH_SETTING;
	char buf[16] = {0};
	int value = 0;

	// 引数が無効なら失敗扱い
	if (outNumber == NULL)
	{
		return false;
	}

	// ログ番号保存ファイル名を組み立て（読込）
	strncat(fileName, FILENAME_LOGNUMBER, sizeof(fileName) - strlen(fileName) - 1);
	strncat(fileName, ".txt", sizeof(fileName) - strlen(fileName) - 1);

	// ファイルが無ければ失敗
	fresult = f_open(&fil, fileName, FA_OPEN_EXISTING | FA_READ);
	if (fresult != FR_OK)
	{
		return false;
	}

	// 1行読み込み
	if (f_gets(buf, (int)sizeof(buf), &fil) == NULL)
	{
		f_close(&fil);
		return false;
	}

	// 数値に変換。0以下は無効
	if (sscanf(buf, "%d", &value) != 1 || value <= 0)
	{
		f_close(&fil);
		return false;
	}

	// 正常値を返す
	*outNumber = (int16_t)value;
	f_close(&fil);
	return true;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 writeSavedLogNumber
// 処理概要     保存ログ番号ファイルへ番号を書き込む（上書き保存）
// 引数         fileNumber: 保存するログ番号
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void writeSavedLogNumber(int16_t fileNumber)
{
	FRESULT fresult;
	FIL fil;
	char fileName[32] = PATH_SETTING;

	// ログ番号保存ファイル名を組み立て（保存）
	strncat(fileName, FILENAME_LOGNUMBER, sizeof(fileName) - strlen(fileName) - 1);
	strncat(fileName, ".txt", sizeof(fileName) - strlen(fileName) - 1);

	fresult = f_open(&fil, fileName, FA_OPEN_ALWAYS | FA_WRITE);
	if (fresult == FR_OK)
	{
		// 先頭から書き込み、古い残りを削除
		f_lseek(&fil, 0);
		// 5桁ゼロ埋めで保存
		f_printf(&fil, "%05d", fileNumber);
		f_truncate(&fil);
	}
	f_close(&fil);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 calcNextLogNumber
// 処理概要     次のログ番号を決定する（保存値優先→SD内最大→1）
// 引数         なし
// 戻り値       次のログ番号
/////////////////////////////////////////////////////////////////////
static int16_t calcNextLogNumber(void)
{
	DIR dir;
	FILINFO info;
	int16_t saved = 0;
	uint32_t maximum = logFileNumber;
	if (readSavedLogNumber(&saved) && saved > 0 && (uint32_t)saved > maximum) maximum = (uint32_t)saved;
	if (f_opendir(&dir, "/") != FR_OK) return 0;
	FRESULT result;
	do {
		result = f_readdir(&dir, &info);
		uint16_t number;
		if (result == FR_OK && logBinaryReservedName(info.fname, &number) && number > maximum) maximum = number;
	} while (result == FR_OK && info.fname[0] != '\0');
	FRESULT closeResult = f_closedir(&dir);
	if (result != FR_OK || closeResult != FR_OK || maximum >= INT16_MAX) return 0;
	return (int16_t)(maximum + 1U);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 getLastLogNumber
// 処理概要     バイナリ保存用に予約した直前ログ番号を取得する
// 引数         なし
// 戻り値       直前ログ番号。未採番の場合は0
/////////////////////////////////////////////////////////////////////
int16_t getLastLogNumber(void)
{
	return (logFileNumber <= INT16_MAX) ? (int16_t)logFileNumber : 0;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 logLastPrimaryRouteValid
// 処理概要     直前に保存した一次走行ログの経路採用可否を返す
// 引数         なし
// 戻り値       true:採用可能 false:保存失敗または検証不成立
/////////////////////////////////////////////////////////////////////
bool logLastPrimaryRouteValid(void)
{
	return lastRunSaved && lastPrimaryRouteValid;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 logLastPrimaryRouteReason
// 処理概要     直前の一次走行ログの経路不採用理由を返す
// 引数         なし
// 戻り値       経路検証の理由コード
/////////////////////////////////////////////////////////////////////
uint8_t logLastPrimaryRouteReason(void)
{
	return primaryRouteValidation.reason;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 logBuildMetadata
// 処理概要     停止時点の走行メタデータを生成する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void logBuildMetadata(void)
{
	columnTitle[0] = 0; // バッファを安全に初期化

	updateBatteryVoltage(); // ログヘッダへ停止時点の電圧を残す
	updateImuTempEndTemperature(); // ログ終了時の温度を取得

	// 走行概要・参照ログ
	setLogHeaderStr("binaryLogNumber", logFileNumber);
	setLogHeaderStrS("optimalTrace", logRunModeName(runLogMode, runSlipSourceLogNumber > 0));
	setLogHeaderStrF("autoStart", autoStart);
	if (autoRunState.currentPlanValid && autoStart > 0U)
	{
		setLogHeaderStr("autoRunNumber", autoRunState.currentRunNumber);
		setLogHeaderStrS("requestedMode", autoRunModeName(autoRunState.currentMode));
		setLogHeaderStr("primaryLogNumber", autoRunPrimaryLogForHeader(&autoRunState, (int16_t)logFileNumber));
		setLogHeaderStr("slipSourceLogNumber", autoRunState.slipSourceLogNumber);
	}
	else
	{
		setLogHeaderStr("autoRunNumber", 0);
		setLogHeaderStrS("requestedMode", "MANUAL");
		setLogHeaderStr("primaryLogNumber", runPrimaryLogNumber);
		setLogHeaderStr("slipSourceLogNumber", runSlipSourceLogNumber);
	}
	setLogHeaderStr("routeSourceLog", pathRouteSourceLog());
	setLogHeaderStr("shortcutLevel", pathRouteShortcutLevel());
	if (isPathRunMode(runLogMode)) setLogHeaderStr("pathSpeedSetUsed", pathRouteSpeedSet()); // 0: PATH群、1: PATH系最高速度群
	setLogHeaderStrF("emcStop", emcStop);
	setLogHeaderStr("sgMarkerAtLogEnd", (int32_t)SGmarker);
	setLogHeaderStr("encRightMarkerAtLogEnd_p", encRightMarker);
	setLogHeaderStr("logExpectedRows", cntSend);
	setLogHeaderStrF("batteryVoltage_V", batteryVoltage_V);

	// ファームウェア識別
	setLogHeaderStrS("fwVersion", FW_VERSION);
	setLogHeaderStrS("gitCommit", GIT_COMMIT);
	setLogHeaderStrS("branch", GIT_BRANCH);
	setLogHeaderStrS("buildDate", BUILD_DATE);
	setLogHeaderStrS("buildTime", BUILD_TIME);

	// 記録形式・整合性
	setLogHeaderStr("binaryDataCrc", (int32_t)savedDataCrc);
	setLogHeaderStr("binarySchema", (int32_t)logStorageSchemaCrcFor(runLogSchema));
	setLogHeaderStr("logDerivedVersion", LOG_BINARY_DERIVED_VERSION);
	setLogHeaderStrS("logXYDistance", "raw_wheel_average");
	if (isPathRunMode(runLogMode)) setLogHeaderStr("pathXYVersion", 2);
	setLogHeaderStr("logDistanceTargetMm", (int32_t)LOG_DISTANCE_MM);

	// 速度・加減速設定
	// メタデータは4096B未満に収める必要があるため、全群は出力しない。
	// この走行の計画で使った速度と加減速度を、旧形式と同じキー名で出力する。bst1500～bst100は横加速度から求めた各半径の速度。
	// DISTANCE/SLIP/一次はDISTANCE群、PATH系は計画時に選んだPATH群またはPATH系最高速度群。
	{
		static const struct
		{
			char *key; // メタデータのキー名
			int16_t radiusMm; // asignVelocity()へ渡す区分の曲率半径[mm]
		} speedKeys[] = {
			{"tgtParam.bstStraight", INT16_MAX}, {"tgtParam.bst1500", 1500}, {"tgtParam.bst1300", 1300},
			{"tgtParam.bst1000", 1000}, {"tgtParam.bst800", 800}, {"tgtParam.bst700", 700},
			{"tgtParam.bst600", 600}, {"tgtParam.bst500", 500}, {"tgtParam.bst400", 400},
			{"tgtParam.bst300", 300}, {"tgtParam.bst200", 200}, {"tgtParam.bst100", 100},
		};
		const bool pathLog = isPathRunMode(runLogMode);
		const bool maxSet = pathLog && pathRouteSpeedSet() == PATH_SPEED_SET_MAX;
		const SpeedTableId table = !pathLog ? SPEED_TABLE_DISTANCE : (maxSet ? SPEED_TABLE_PATH_MAX : SPEED_TABLE_PATH);
		for (size_t i = 0U; i < sizeof(speedKeys) / sizeof(speedKeys[0]); i++)
		{
			setLogHeaderStrF(speedKeys[i].key, asignVelocity(table, speedKeys[i].radiusMm));
		}
		setLogHeaderStrF("latAccel", !pathLog ? tgtParam.distLatAccel : (maxSet ? tgtParam.maxLatAccel : tgtParam.pathLatAccel));
		setLogHeaderStrF("latAccelR100", !pathLog ? tgtParam.distLatAccelR100 : (maxSet ? tgtParam.maxLatAccelR100 : tgtParam.pathLatAccelR100));
		setLogHeaderStrF("tgtParam.acceleF", !pathLog ? tgtParam.distAcceleF : (maxSet ? tgtParam.maxAcceleF : tgtParam.acceleF));
		setLogHeaderStrF("tgtParam.acceleD", !pathLog ? tgtParam.distAcceleD : (maxSet ? tgtParam.maxAcceleD : tgtParam.acceleD));
	}
	// 速度群によらない設定（メタデータ出力1の項目）
#define SPEED_PARAM_LOG_0(member)
#define SPEED_PARAM_LOG_1(member) setLogHeaderStrF("tgtParam." #member, tgtParam.member);
#define SPEED_PARAM_LOG(member, initial, label, step, minimum, maximum, unit, metadata) \
    SPEED_PARAM_LOG_##metadata(member)
    SPEED_PARAM_FIELDS(SPEED_PARAM_LOG)
#undef SPEED_PARAM_LOG
#undef SPEED_PARAM_LOG_1
#undef SPEED_PARAM_LOG_0

	// PID・速度フィードフォワード
	setLogHeaderStr("lineGainPolicyVersion", LINE_GAIN_POLICY_VERSION);
	setLogHeaderStrF("lineTraceCtrl.kp", lineTraceCtrl.kp);
	setLogHeaderStrF("lineTraceCtrl.ki", lineTraceCtrl.ki);
	setLogHeaderStrF("lineTraceCtrl.kd", lineTraceCtrl.kd);
	setLogHeaderStrF("lineTraceOmegaFBCtrl.kp", lineTraceOmegaFBCtrl.kp);
	setLogHeaderStrF("lineTraceOmegaFBCtrl.ki", lineTraceOmegaFBCtrl.ki);
	setLogHeaderStrF("lineTraceOmegaFBCtrl.kd", lineTraceOmegaFBCtrl.kd);
	setLogHeaderStrF("veloCtrl.kp", veloCtrl.kp);
	setLogHeaderStrF("veloCtrl.ki", veloCtrl.ki);
	setLogHeaderStrF("veloCtrl.kd", veloCtrl.kd);
	setLogHeaderStrF("speedFeedForwardGain", speedFeedForwardGain);
	setLogHeaderStrF("yawRateCtrl.kp", yawRateCtrl.kp);
	setLogHeaderStrF("yawRateCtrl.ki", yawRateCtrl.ki);
	setLogHeaderStrF("yawRateCtrl.kd", yawRateCtrl.kd);

	// 経路追従・ショートカット設定
	setLogHeaderStr("shortcutSettings.maxLevel", runShortcutSettings.maxLevel);
	setLogHeaderStr("shortcutSettings.lookaheadBaseMm", runShortcutSettings.lookaheadBaseMm);
	setLogHeaderStr("shortcutSettings.lookaheadPerMpsMm", runShortcutSettings.lookaheadPerMpsMm);
	setLogHeaderStr("shortcutSettings.kLateral_x100", runShortcutSettings.kLateral_x100);
	setLogHeaderStr("shortcutSettings.kHeading_x100", runShortcutSettings.kHeading_x100);
	setLogHeaderStr("shortcutSettings.lineAlpha_x1000", runShortcutSettings.lineAlpha_x1000);
	setLogHeaderStr("shortcutSettings.lineThetaGain_x1e9", runShortcutSettings.lineThetaGain_x1e9);
	setLogHeaderStr("routeControllerVersion", PATH_ROUTE_CONTROLLER_VERSION);
	setLogHeaderStr("pathObservationPolicyVersion", 1);
	setLogHeaderStr("pathWhiteMapVersion", PATH_WHITE_MAP_VERSION);
	setLogHeaderStr("pathFusionEstimator", PATH_FUSION_ESTIMATOR_VERSION);
	setLogHeaderStr("pathProgressPolicyVersion", PATH_PROGRESS_POLICY_VERSION);
	setLogHeaderStr("pathSlipModelVersion", PATH_SLIP_MODEL_VERSION);
	setLogHeaderStr("pathYawFeedForwardVersion", PATH_CURVE_YAW_FF_VERSION);
	setLogHeaderStrFPrecision("pathYawPreviewTime_ms", PATH_CURVE_YAW_PREVIEW_TIME_MS, 2U);
	setLogHeaderStrFPrecision("pathSpeedPreviewTime_ms", PATH_SPEED_PREVIEW_TIME_MS, 2U);
	setLogHeaderStrS("pathYawSpeedSource", "encoder_1ms");
	setLogHeaderStr("pathUnmatchedAccelHoldVersion", PATH_UNMATCHED_ACCEL_HOLD_VERSION);
	setLogHeaderStr("pathObservationNoLineStopMs", PATH_OBSERVATION_STOP_MS);
	setLogHeaderStr("pathObservationNoMatchStopMs", PATH_OBSERVATION_MATCH_STOP_MS);

	// 経路追従の終了状態・累積診断
	const PathProgressDiagnostics *progressDiagnostics = pathProgressDiagnostics();
	bool progressPathRun = isPathRunMode(optimalTrace);
	setLogHeaderStrFPrecision("pathLoopPeriod_mm",
		isPathRunMode(optimalTrace) ? pathRunLoopPeriodMm() : 0.0f, 3U);
	setLogHeaderStr("pathConfidenceAtEnd", isPathRunMode(optimalTrace) ? pathLogConfidencePermille : 0);
	setLogHeaderStr("pathObservationAgeAtEnd_ms", isPathRunMode(optimalTrace) ? pathLogObservationAgeMs : 0);
	setLogHeaderStrFPrecision("pathGyroBiasAtEnd_dps",
		isPathRunMode(optimalTrace) ? pathFollowerGyroBiasDps() : 0.0f, 6U);
	setLogHeaderStrFPrecision("pathProgressApplied_mm", progressPathRun ? progressDiagnostics->applied_mm : 0.0f, 3U);
	setLogHeaderStr("pathProgressAccepted", progressPathRun ? progressDiagnostics->accepted : 0U);
	setLogHeaderStr("pathProgressReasonAtEnd", progressPathRun ? progressDiagnostics->reason : PATH_PROGRESS_DISABLED);

	// スリップ検出・速度計画
	setLogHeaderStr("slipDetectorVersion", SLIP_V2_VERSION);
	setLogHeaderStrS("slipDetectorMode", "ACTIVE_V2");
	setLogHeaderStr("slipPlannerVersion", 3);
	setLogHeaderStrS("slipPlannerPolicy", "flag_sample_fraction");
	setLogHeaderStr("slipFastMs", SLIP_V2_FAST_MS);
	setLogHeaderStr("slipSlowMs", SLIP_V2_SLOW_MS);
	setLogHeaderStr("slipFilterMs", SLIP_V2_FILTER_MS);
	setLogHeaderStr("slipAccelDelayMs", SLIP_V2_ACCEL_DELAY_MS);
	setLogHeaderStr("slipGyroDelayMs", SLIP_V2_GYRO_DELAY_MS);
	setLogHeaderStr("slipYawEncDelayMs", SLIP_V2_ENCODER_YAW_DELAY_MS);
	setLogHeaderStr("slipOnMs", SLIP_V2_ON_MS);
	setLogHeaderStr("slipOffMs", SLIP_V2_OFF_MS);
	setLogHeaderStrS("slipLongPolicy", SLIP_V2_LONG_POLICY);
	setLogHeaderStrFPrecision("slipLongOn_mps2", SLIP_V2_LONG_ON, 9U);
	setLogHeaderStrFPrecision("slipLongOff_mps2", SLIP_V2_LONG_OFF, 9U);
	setLogHeaderStrS("slipLatPolicy", SLIP_V2_LAT_POLICY);
	setLogHeaderStrFPrecision("slipLatOn_mps2", SLIP_LAT_CANDIDATE_ON, 9U);
	setLogHeaderStrFPrecision("slipLatOff_mps2", SLIP_LAT_CANDIDATE_OFF, 9U);
	setLogHeaderStr("slipLatCandidateVersion", SLIP_LAT_CANDIDATE_VERSION);
	setLogHeaderStrFPrecision("slipLatCandidateOn_mps2", SLIP_LAT_CANDIDATE_ON, 9U);
	setLogHeaderStrFPrecision("slipLatCandidateOff_mps2", SLIP_LAT_CANDIDATE_OFF, 9U);
	setLogHeaderStrS("slipLatCandidateFormula", "lpf_neutral_minus_windowed_tangent_X");
	setLogHeaderStrFPrecision("slipLatCandidateLpf", SLIP_LAT_CANDIDATE_LPF_COEF, 6U);
	setLogHeaderStrS("slipLatCandidateLpfInit", "first_valid_neutral_reset_on_invalid");
	setLogHeaderStrS("slipLatCandidateAxes", "Xright_Yforward_CWpositive_unverified");
	setLogHeaderStrFPrecision("slipLatOffsetX_m", IMU_OFFSET_X_M, 8U);
	setLogHeaderStrFPrecision("slipLatOffsetY_m", IMU_OFFSET_Y_M, 8U);
	setLogHeaderStrFPrecision("slipLatAlphaLpf", IMU_ALPHA_LPF_COEF, 6U);
	setLogHeaderStrFPrecision("slipYawOn_dps", SLIP_V2_YAW_ON_DPS, 9U);
	setLogHeaderStrFPrecision("slipYawOff_dps", SLIP_V2_YAW_OFF_DPS, 9U);
	setLogHeaderStrFPrecision("slipYawWidth_m", SLIP_V2_YAW_WIDTH_M, 9U);
	setLogHeaderStrFPrecision("slipYawOffset_mps", SLIP_V2_YAW_OFFSET_MPS, 9U);
	setLogHeaderStrFPrecision("slipYawScaleDiff", SLIP_V2_YAW_SCALE_DIFF, 9U);
	setLogHeaderStrS("slipYawCalibration", "13074-13083_empirical");

	// IMU校正・温度補正
	setLogHeaderStrFPrecision("gyroScaleCoeff", COEFF_DPD, 6U);
	setLogHeaderStr("imuCalibrationValid", runImuCalibrationValid ? 1 : 0);
	setLogHeaderStr("imuCalibrationSamples", runImuCalibrationSamples);
	setLogHeaderStr("imuCalibrationReadErrors", runImuCalibrationReadErrors);
	setLogHeaderStrFPrecision("imuGyroOffsetZ_dps", angleOffset[2], 3U);
	setLogHeaderStr("imuTempCalibrationValid", imuTempCalibrationValid ? 1 : 0);
	setLogHeaderStr("imuTempCalibrationSamples", imuTempCalibrationSamples);
	setLogHeaderStr("imuTempCalibrationReadErrors", imuTempCalibrationReadErrors);
	setLogHeaderStrFPrecision("imuTempCalibrationStart_C", imuTempCalibrationStart_C, 3U);
	setLogHeaderStrFPrecision("imuTempCalibration_C", imuTempCalibration_C, 3U);
	setLogHeaderStrFPrecision("imuTempCalibrationEnd_C", imuTempCalibrationEnd_C, 3U);
	setLogHeaderStr("imuTempCompEnabled", imuTempCorrectionEnabled ? 1 : 0);
	setLogHeaderStrFPrecision("imuTempCoeff_dpsPerC", imuTempCoeff_dpsPerC, 6U);
	setLogHeaderStrFPrecision("imuTempEnd_C", imuTempEnd_C, 3U);

	// ラインセンサー取得・校正
	setLogHeaderStr("lineAcquisitionPolicyVersion", LINE_SENSOR_ACQUISITION_POLICY_VERSION);
	setLogHeaderStr("lineControlIrqPriority", CONTROL_IRQ_PREEMPT_PRIORITY);
	setLogHeaderStr("lineSensorCalibrationValid", runLineSensorCalibrationValid ? 1 : 0);
	for (uint8_t i = 0U; i < NUM_SENSORS; i++)
	{
		char name[24];
		snprintf(name, sizeof(name), "lSensorMax%u", (unsigned)i);
		setLogHeaderStr(name, runLineSensorMax[i]);
		snprintf(name, sizeof(name), "lSensorMin%u", (unsigned)i);
		setLogHeaderStr(name, runLineSensorMin[i]);
	}

	// 距離換算・一次経路の受入検証
	setLogHeaderStr("encoderPulsePerMeter", PULSE_METER);
	setLogHeaderStr("distanceScalePulsePerMeter", PULSE_METER);
	setLogHeaderStr("distanceScaleVerified", primaryRouteValidation.distanceScaleVerified ? 1 : 0);
	setLogHeaderStr("distanceScaleError_p", primaryRouteValidation.distanceScaleError_p);
	setLogHeaderStr("pathSourceFormatVersion", PATH_SOURCE_FORMAT_VERSION);
	setLogHeaderStr("closureValid", primaryRouteValidation.closureValid ? 1 : 0);
	setLogHeaderStr("closureReason", primaryRouteValidation.reason);
	setLogHeaderStr("goalMarkerOnsetValid", primaryRouteValidation.goalMarkerOnsetValid ? 1 : 0);
	setLogHeaderStr("goalMarkerOnset_p", primaryRouteValidation.goalMarkerOnset_p);
	setLogHeaderStrFPrecision("goalMarkerX_mm", primaryRouteValidation.goalMarkerX_mm, 2U);

	strncat((char *)columnTitle, "\n", sizeof(columnTitle) - strlen((char *)columnTitle) - 1);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 initLog
// 処理概要     バイナリ保存用のファイルを作成
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void initLog(void)
{
	memset((void *)&logWriteStats, 0, sizeof(logWriteStats));
	logWriteStats.version = LOG_WRITE_STATS_VERSION;
	logWriteTaskTickValid = false;
	FRESULT fresult;		// f_write status
	// 開始時に列定義とレコード長を固定し、途中のモード参照で混在させない。
	runLogMode = optimalTrace;
	runLogSchema = isPathRunMode(runLogMode) ? &logPathSchema : &logLineSchema;
	pathFollowerResetCorrectionLog();
	lastRunSaved = false;
	lastPrimaryRouteValid = false;
	runImuCalibrationValid = IMU_CalibrationReady();
	runImuCalibrationSamples = IMU_CalibrationSamples();
	runImuCalibrationReadErrors = IMU_CalibrationReadErrors();
	memcpy(runLineSensorMax, lSensorMax, sizeof(runLineSensorMax));
	memcpy(runLineSensorMin, lSensorMin, sizeof(runLineSensorMin));
	runLineSensorCalibrationValid = isLineSensorCalibrationValid();
	runShortcutSettings = shortcutSettings;
	runPrimaryLogNumber = 0;
	runSlipSourceLogNumber = 0;
	if (optimalTrace == BOOST_DISTANCE && runMemoryOwner == RUN_MEMORY_DISTANCE &&
		numPPADarry > 0 && numPPADarry <= OPT_BUFF_SIZE && analyzedNumber > 0)
	{
		// SLIPも同じ距離計画を使い、analyzedNumberは元の一次ログ番号を保持する。
		runPrimaryLogNumber = analyzedNumber;
		runSlipSourceLogNumber = analyzedSlipSourceNumber;
	}
	else if (isPathRunMode(optimalTrace) &&
		runMemoryOwner == RUN_MEMORY_PATH && pathRouteCount() > 1U && pathRouteSourceLog() > 0)
	{
		runPrimaryLogNumber = pathRouteSourceLog();
	}
	primaryRouteValidation = (PrimaryRouteValidation){false, false, false, 0, 0, 0.0F, 1U};
	// 走行ごとの記録件数を初期化する
	cntSend = 0;
	char fileName[20];
	int16_t next = calcNextLogNumber();
	if (!logRecoveryReady || next <= 0) { logRecoveryReady = false; return; }
	logFileNumber = (uint16_t)next;
	logBinaryName(fileName, sizeof(fileName), logFileNumber, "tmp");
	fresult = f_open(&fil_W, fileName, FA_CREATE_NEW | FA_WRITE | FA_READ);
	logTempOpen = (fresult == FR_OK);
	if (fresult != FR_OK)
	{
		logRecoveryReady = false;
		printf("error opening log file: %d\r\n", fresult); // エラー内容を出力
		// ファイルオープンに失敗した場合はmicroSDを使用不可とする
		return;          // ログ初期化を中止
	}
	logBufferWriterInit(&logBufferWriter, logBuffers);
#if _USE_EXPAND
	/* Best-effort contiguous preallocation to reduce FAT updates during logging. */
	fresult = f_expand(&fil_W, (FSIZE_t)LOG_TEMP_PREALLOC_BYTES, 1);
	if (fresult != FR_OK)
	{
		printf("f_expand failed: %d\r\n", fresult);
	}
#endif
	memset(logBuffers[0], 0, LOG_BINARY_HEADER_BYTES);
	UINT headerWritten = 0U;
	fresult = f_write(&fil_W, logBuffers[0], LOG_BINARY_HEADER_BYTES, &headerWritten);
	if (fresult == FR_OK && headerWritten != LOG_BINARY_HEADER_BYTES) fresult = FR_DISK_ERR;
	if (fresult == FR_OK) fresult = f_lseek(&fil_W, LOG_BINARY_HEADER_BYTES);
	if (fresult != FR_OK)
	{
		printf("initLog header/seek error: %d\r\n", fresult);
		f_close(&fil_W);
		logTempOpen = false;
		logRecoveryReady = false;
		logBufferWriter.writeFailed = true;
		return;
	}
	dbg_overflow = 0;
	markerOverflow = false;
	logOverflow = false;				// ログバッファ状態フラグをリセット
}
/////////////////////////////////////////////////////////////////////
// モジュール名 writeLogBufferPuts
// 処理概要     保存する変数をバッファに転送する
// 引数         c:8bit変数の数s:16bit変数の数i:32bit変数の数f:float変数の数
// 戻り値       true: バッファへ1記録保存成功、false: 未保存
/////////////////////////////////////////////////////////////////////
bool writeLogBufferPuts(void)
{
	if (modeLOG)
	{
		if (sd_is_analysis_active())
		{
			return false;
		}
		if (logBufferWriter.writeFailed || logBufferWriter.overflow || cntSend == UINT16_MAX)
		{
			if (cntSend == UINT16_MAX) logOverflow = true;
			return false;
		}
		// スキーマから固定レコードサイズを算出。
		if (!logBufferWriterBeginRecord(&logBufferWriter, runLogSchema->recordBytes))
		{
			logOverflow = true;
			logWriteStats.overflowAtMs = cntRun;
			dbg_overflow++;
			return false;
		}

		// スキーマ順でバイナリ書き込みを展開。
#define LOG_SEND_U8(value) send8bit((uint8_t)(value))
#define LOG_SEND_U16(value) send16bit((uint16_t)(value))
#define LOG_SEND_S16(value) send16bit((uint16_t)(int16_t)(value))
#define LOG_SEND_U32(value) send32bit((uint32_t)(value))
#define LOG_SEND_S32(value) send32bit((uint32_t)(int32_t)(value))
#define LOG_SEND_F32(value) logSendFloat((float)(value))
#define LOG_SEND_FIELD(type, name, fmt, expr) LOG_SEND_##type(expr);
#define LOG_SEND_SKIP(type, name, fmt, expr)
		if (runLogSchema->lineTrace) {
			LOG_FIELD_LIST_LINE(LOG_SEND_FIELD, LOG_SEND_SKIP)
		} else {
			LOG_FIELD_LIST(LOG_SEND_FIELD, LOG_SEND_SKIP)
		}
#undef LOG_SEND_FIELD
#undef LOG_SEND_SKIP
#undef LOG_SEND_U8
#undef LOG_SEND_U16
#undef LOG_SEND_S16
#undef LOG_SEND_U32
#undef LOG_SEND_S32
#undef LOG_SEND_F32

		if (logBufferWriterEndRecord(&logBufferWriter))
		{
			cntSend++;
			if (logBufferWriter.queued > logWriteStats.queueMax) logWriteStats.queueMax = logBufferWriter.queued;
			pathFollowerResetCorrectionLog();
			return true;
		}
		else
		{
			logOverflow = true;
			logWriteStats.overflowAtMs = cntRun;
			dbg_overflow++;
		}
	}
	return false;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 writeLogPuts
// 処理概要     バッファをSDカードに転送する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void writeLogPuts(void)
{
	FRESULT fresult;		// f_write status
	UINT writtenlog = 0;

	if (sd_is_analysis_active())
	{
		return; // avoid writes during analysis
	}

	if (sd_fatfs_is_locked())
	{
		return; // skip while SD is locked
	}
	if (!modeLOG && logBufferWriter.queued == 0U)
	{
		return; // skip if no pending write
	}

	const uint32_t taskTick = HAL_GetTick();
	// 停止動作中は書込処理を呼ばないため、記録中の間隔だけを測る。
	if (modeLOG && logWriteTaskTickValid && taskTick - logWriteTaskTick > logWriteStats.taskGapMaxMs)
	{
		logWriteStats.taskGapMaxMs = taskTick - logWriteTaskTick;
	}
	logWriteTaskTick = taskTick;
	logWriteTaskTickValid = true;

	if (logBufferWriter.queued != 0U)
	{
		if (!sd_fatfs_try_lock())
		{
			return;
		}
		const uint32_t writeLength = LOG_BUFFER_SIZE_BYTES;
		const uint32_t writeAt = cntRun;
		fresult = f_write(&fil_W, logBufferWriter.buffers[logBufferWriter.flushIndex], (UINT)writeLength, &writtenlog);
		logWriteTaskTick = HAL_GetTick();
		if (logWriteTaskTick - taskTick > logWriteStats.writeMaxMs)
		{
			logWriteStats.writeMaxMs = logWriteTaskTick - taskTick;
			logWriteStats.writeMaxAtMs = writeAt;
		}
		if (fresult != FR_OK || writtenlog != (UINT)writeLength)
		{
			uint32_t primask = __get_PRIMASK();
			__disable_irq();
			(void)logBufferWriterWriteSucceeded(&logBufferWriter,
				fresult == FR_OK, writeLength, (uint32_t)writtenlog);
			__set_PRIMASK(primask);
			sd_fatfs_unlock();
			return;
		}

		{
			uint32_t primask = __get_PRIMASK();
			__disable_irq();
			logBufferWriterCompleteWrite(&logBufferWriter);
			__set_PRIMASK(primask);
		}
		sd_fatfs_unlock();
	}
}


/////////////////////////////////////////////////////////////////////
// モジュール名 logPutWriteStats
// 処理概要     走行中のSD書込の計測値を、作成済みヘッダの未使用領域へ加えてCRCを更新する
// 引数         bytes: logBinaryEncodeHeaderで作成した512 Bヘッダ
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void logPutWriteStats(uint8_t bytes[LOG_BINARY_HEADER_BYTES])
{
	const uint32_t values[] = {logWriteStats.version, logWriteStats.writeMaxMs, logWriteStats.writeMaxAtMs,
		logWriteStats.taskGapMaxMs, logWriteStats.queueMax, logWriteStats.overflowAtMs};
	_Static_assert(sizeof(values) == sizeof(LogWriteStats), "write stats layout mismatch");
	for (uint32_t i = 0U; i < sizeof(values) / sizeof(values[0]); i++)
	{
		logBinaryPut32(bytes + LOG_BINARY_WRITE_STATS_OFFSET + i * 4U, values[i]);
	}
	logBinaryPut32(bytes + 40, logBinaryHeaderCrc(bytes));
}
/////////////////////////////////////////////////////////////////////
// モジュール名 endTempFile
// 処理概要     一時ファイル終了処理
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void endTempFile(void)
{
	if (logTempOpen) { f_close(&fil_W); logTempOpen = false; }
}
/////////////////////////////////////////////////////////////////////
// モジュール名 endLog
// 処理概要     バイナリを確定保存し、一次経路の有効性を検証する
// 引数         なし
// 戻り値       true: バイナリ保存完了 false: 保存失敗
/////////////////////////////////////////////////////////////////////
bool endLog(void)
{
	lastRunSaved = false;
	lastPrimaryRouteValid = false;
	modeLOG = false;
	logRecoveryReady = false;
	if (!logTempOpen) return false;
	FRESULT fresult;
	UINT writtenlog;
	while (logBufferWriter.queued != 0U) // 確定処理前に保留中の書込を完了する
	{
		writeLogPuts();
	}
	if (logBufferWriter.writeFailed || logOverflow || markerOverflow)
	{
		f_close(&fil_W);
		logTempOpen = false;
		return false;
	}

	// キュー排出後から確定完了までは、停止中I/Oと共有バッファを占有する。
	if (!sd_fatfs_lock(500U)) return false;
	uint32_t finalWriteLength = logBufferWriterPrepareFinalWrite(&logBufferWriter);
	if (finalWriteLength > 0U)
	{
		fresult = f_write(&fil_W, logBufferWriter.activeBuffer, (UINT)finalWriteLength, &writtenlog);
		if (fresult != FR_OK || writtenlog != (UINT)finalWriteLength)
		{
			(void)logBufferWriterWriteSucceeded(&logBufferWriter,
				fresult == FR_OK, finalWriteLength, (uint32_t)writtenlog);
			printf("f_write error in endLog: %d (%lu/%lu)\r\n", fresult,
				(unsigned long)writtenlog, (unsigned long)finalWriteLength);
			f_close(&fil_W);
			logTempOpen = false;
			sd_fatfs_unlock();
			return false;
		}
	}

	bool success = false;
	LogBinaryHeader header = {logFileNumber, LOG_SCHEMA_PROFILE_LIGHT, runLogSchema->recordBytes,
		cntSend, 0U, 0U, 0U, logStorageSchemaCrcFor(runLogSchema), runLogSchema->textBytes,
        runLogSchema->columns, LOG_BINARY_DERIVED_VERSION};
	FSIZE_t dataEnd = LOG_BINARY_HEADER_BYTES + (FSIZE_t)cntSend * header.recordBytes;
	const LogSaveCheck saved = {logBufferWriter.writeFailed, runImuCalibrationValid,
		runImuCalibrationSamples, runImuCalibrationReadErrors};
	if (f_lseek(&fil_W, dataEnd) != FR_OK || f_truncate(&fil_W) != FR_OK || f_sync(&fil_W) != FR_OK) goto finish;
	if (isPathRunMode(runLogMode))
	{
		// キュー排出済みの共有I/O領域へ切り替え、同じtmpの計画XYだけ補完する。
		FRESULT closed = f_close(&fil_W);
		logTempOpen = false;
		if (closed != FR_OK || !logPatchPathXY(&header)) goto finish;
	}
	if (!logStorageScanRecords(&fil_W, &header, &saved, &primaryRouteValidation, &savedDataCrc)) goto finish;
	logBuildMetadata();
	header.metadataBytes = (uint32_t)strlen(columnTitle);
	header.dataCrc = savedDataCrc;
	header.metadataCrc = ~logBinaryCrcUpdate(UINT32_MAX, (const uint8_t *)columnTitle, header.metadataBytes);
	if (f_lseek(&fil_W, dataEnd) != FR_OK ||
        f_write(&fil_W, runLogSchema->text, header.schemaBytes, &writtenlog) != FR_OK || writtenlog != header.schemaBytes ||
		f_write(&fil_W, columnTitle, header.metadataBytes, &writtenlog) != FR_OK || writtenlog != header.metadataBytes) goto finish;
	logBinaryEncodeHeader(logBuffers[0], &header);
	logPutWriteStats(logBuffers[0]);
	if (f_lseek(&fil_W, 0U) != FR_OK ||
		f_write(&fil_W, logBuffers[0], LOG_BINARY_HEADER_BYTES, &writtenlog) != FR_OK || writtenlog != LOG_BINARY_HEADER_BYTES ||
		f_sync(&fil_W) != FR_OK) goto finish;
	success = true;
finish:
	if (logTempOpen && f_close(&fil_W) != FR_OK) success = false;
	logTempOpen = false;
	char temporary[20], binary[20];
	logBinaryName(temporary, sizeof(temporary), logFileNumber, "tmp");
	logBinaryName(binary, sizeof(binary), logFileNumber, "bin");
	if (success && f_rename(temporary, binary) != FR_OK) success = false;
	if (success) {
		writeSavedLogNumber((int16_t)logFileNumber);
		lastPrimaryRouteValid = optimalTrace == BOOST_NONE && primaryRouteValidation.closureValid;
		logRecoveryReady = true;
		cntSend = 0;
		lastRunSaved = success;
	}
	sd_fatfs_unlock();
	// close・rename・番号保存まで済んだbinだけを、停止中にPCへ渡す。
	if (success) logTransferSendSaved(logFileNumber);
	return success;
}


// バイナリ列オフセットだけを生成する。値を構造体として直接参照しない。
typedef struct __attribute__((packed)) {
#define LOG_PATH_MEMBER(type, name, fmt, expr) LOG_CTYPE_##type name;
#define LOG_PATH_SKIP(type, name, fmt, expr)
    LOG_FIELD_LIST(LOG_PATH_MEMBER, LOG_PATH_SKIP)
#undef LOG_PATH_MEMBER
#undef LOG_PATH_SKIP
} LogPathStoredRecord;
_Static_assert(sizeof(LogPathStoredRecord) == LOG_RECORD_SIZE_BYTES, "path record offsets mismatch");

/////////////////////////////////////////////////////////////////////
// モジュール名 logPathPutFloat
// 処理概要     追加座標のF32生ビットを既存レコードと同じビッグエンディアンで格納する
// 引数         bytes: 4バイト出力先、value: 座標[mm]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void logPathPutFloat(uint8_t *bytes, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0U; i < 4U; i++) bytes[i] = (uint8_t)(bits >> (24U - i * 8U));
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logPatchPathXYRecords
// 処理概要     走行記録を6KiB以内のまとまりで1回走査し、追加XYだけを変更して書き戻す
// 引数         header: 走行記録形式
// 戻り値       true: 全件補完成功、false: 不正な形式・点番号またはI/O失敗
/////////////////////////////////////////////////////////////////////
static bool logPatchPathXYRecords(const LogBinaryHeader *header)
{
    if (header->recordBytes != sizeof(LogPathStoredRecord)) return false;
    const uint32_t capacity = sizeof(logIoMemory.patch) / header->recordBytes;
    for (uint32_t row = 0U; row < header->rows;) {
        uint32_t count = header->rows - row;
        if (count > capacity) count = capacity;
        UINT length = (UINT)(count * header->recordBytes);
        FSIZE_t position = LOG_BINARY_HEADER_BYTES + (FSIZE_t)row * header->recordBytes;
        UINT read, written;
        if (f_lseek(&fil_W, position) != FR_OK ||
            f_read(&fil_W, logIoMemory.patch, length, &read) != FR_OK || read != length) return false;
        for (uint32_t i = 0U; i < count; i++) {
            uint8_t *record = logIoMemory.patch + i * header->recordBytes;
            const uint8_t *indexBytes = record + offsetof(LogPathStoredRecord, optimalIndex);
            uint16_t index = (uint16_t)(((uint16_t)indexBytes[0] << 8U) | indexBytes[1]);
            if (index >= pathRunRouteCount()) return false;
            RoutePoint planned;
            if (!pathRunRouteExportPoint(index, &planned)) return false;
            logPathPutFloat(record + offsetof(LogPathStoredRecord, pathPlanX_mm), planned.x_mm);
            logPathPutFloat(record + offsetof(LogPathStoredRecord, pathPlanY_mm), planned.y_mm);
        }
        if (f_lseek(&fil_W, position) != FR_OK ||
            f_write(&fil_W, logIoMemory.patch, length, &written) != FR_OK || written != length) return false;
        row += count;
    }
    return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logPatchPathXY
// 処理概要     停止後のtmpへ使用計画XYを補完し、通常のCRC確定へ渡す
// 引数         header: 走行別記録形式（呼出前にキュー排出・sync・一時ファイルclose済み）
// 戻り値       true: 補完成功、false: 保存失敗（未確定tmpは保持）
/////////////////////////////////////////////////////////////////////
static bool logPatchPathXY(const LogBinaryHeader *header)
{
    if (__get_IPSR() != 0U || !sd_fatfs_is_locked() || !logStorageCanRead() ||
        (patternTrace > 10U && patternTrace < 100U && emcStop == 0U)) return false;
    if (!pathRunRouteExportMatches()) return false;
    // 走行中のキュー排出・close後だけ、6KiB全体を更新用へ切り替える。
    char name[20];
    logBinaryName(name, sizeof(name), logFileNumber, "tmp");
    if (f_open(&fil_W, name, FA_READ | FA_WRITE | FA_OPEN_EXISTING) != FR_OK) return false;
    logTempOpen = true;
    return logPatchPathXYRecords(header) && f_sync(&fil_W) == FR_OK;
}


/////////////////////////////////////////////////////////////////////
// モジュール名 logCheckStoredHeaders
// 処理概要     保存済みbinのヘッダを検証し未確定tmpの存在を確認する
// 引数         なし
// 戻り値       true: 列挙成功 false: 不正ログまたはI/Oエラー
/////////////////////////////////////////////////////////////////////
static bool logCheckStoredHeaders(void)
{
    DIR dir;
    FILINFO info;
    if (f_opendir(&dir, "/") != FR_OK) return false;
    bool success = true;
    FRESULT result;
    do {
        result = f_readdir(&dir, &info);
        if (result != FR_OK) { success = false; break; }
        uint16_t number;
        if (logBinaryParseName(info.fname, "tmp", &number)) logTempWarning = true;
        if (!logBinaryParseName(info.fname, "bin", &number)) continue;
        FIL file;
        LogBinaryHeader header;
        if (f_open(&file, info.fname, FA_READ | FA_OPEN_EXISTING) != FR_OK) { success = false; break; }
        bool valid = logStorageReadContainerHeader(&file, number, &header);
        if (f_close(&file) != FR_OK) valid = false;
        if (!valid) { success = false; break; }
    } while (info.fname[0] != '\0');
    if (f_closedir(&dir) != FR_OK) success = false;
    return success;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logPrepareBinaryStorage
// 処理概要     起動時にbinのヘッダ・実長と未確定tmpを確認し、原本を保持する
// 引数         なし
// 戻り値       true: 保存開始可能 false: I/Oまたはヘッダ不正
/////////////////////////////////////////////////////////////////////
bool logPrepareBinaryStorage(void)
{
    if (modeLOG || logTempOpen || logBufferWriter.queued != 0U ||
        !sd_fatfs_lock(500U)) { logRecoveryReady = false; return false; }
    logTempWarning = false;
    bool result = logCheckStoredHeaders();
    sd_fatfs_unlock();
    logRecoveryReady = result;
    return result;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logRecoveryIsReady
// 処理概要     binの保存・初期確認に成功し新規走行を開始可能か取得する
// 引数         なし
// 戻り値       true: 開始可能 false: 保存・復旧失敗
/////////////////////////////////////////////////////////////////////
bool logRecoveryIsReady(void) { return logRecoveryReady; }

/////////////////////////////////////////////////////////////////////
// モジュール名 logHasIncompleteTemp
// 処理概要     起動時に未確定ログを検出したか取得する
// 引数         なし
// 戻り値       true: 未確定ログあり false: なし
/////////////////////////////////////////////////////////////////////
bool logHasIncompleteTemp(void) { return logTempWarning; }

/////////////////////////////////////////////////////////////////////
// モジュール名 getFileNumbers
// 処理概要     ファイル名から番号を取得し配列に格納する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
int16_t getFileNumbers(void)
{
	DIR dir;		// Directory
	FILINFO fno;	// File Info
	FRESULT fresult;		// f_write status


	for(uint16_t j=0;j<FILENUMBER_NUM;j++){
		fileNumbers[j] = 0; // 配列を初期化
	}

    fresult = f_opendir(&dir, "/"); // directory open
	if (fresult == FR_OK)
	{
		endFileIndex = 0; // 最終インデックスを初期化
		do
		{
			fresult = f_readdir(&dir, &fno);
			if (fresult != FR_OK)
			{
				// ディレクトリ読み込みに失敗した場合はループを抜けてフラグを設定
				getFileNumbersError = true;
				printf("f_readdir error: %d\r\n", fresult); // エラー内容を出力
				break;
			}
			uint16_t binaryNumber;
			if (logBinaryParseName(fno.fname, "bin", &binaryNumber) && endFileIndex < FILENUMBER_NUM)
			{
				// 機体から解析できる現行binだけを選択対象とする。
				fileNumbers[endFileIndex] = (int16_t)binaryNumber;
				endFileIndex++;
			}
		} while (fno.fname[0] != 0); // ファイルの有無を確認

		// ファイル数を保存
		int16_t fileCount = endFileIndex;
		// バブルソートでファイル番号を昇順に並べ替え
		for (int16_t i = 0; i < fileCount - 1; i++)
		{
			for (int16_t j = i + 1; j < fileCount; j++)
			{
				if (fileNumbers[i] > fileNumbers[j])
				{
					int16_t tmp = fileNumbers[i];
					fileNumbers[i] = fileNumbers[j];
					fileNumbers[j] = tmp; // 要素を交換
				}
			}
		}
		// PCへの取込前に原本を失わないよう、機体側では古いログを自動削除しない。
		endFileIndex = fileCount - 1;	// 最終インデックスを更新
		fileIndexLog = endFileIndex;	// 現在のログ番号を最終インデックスに設定
	}

	f_closedir(&dir); // directory close

	return endFileIndex;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 setLogHeaderStr
// 処理概要     ログCSVのヘッダーに "変数名=値" を追記する
// 引数         name: 変数名 value: 値
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void setLogHeaderStr(char *name, int32_t value)
{
	char headerStr[64];

	snprintf((char *)headerStr, sizeof(headerStr), "%s=%ld,", name, (long)value); // バッファサイズを指定して安全に変換
	strncat((char *)columnTitle, (char *)headerStr, sizeof(columnTitle) - strlen((char *)columnTitle) - 1); // バッファサイズを指定して安全に結合
}
/////////////////////////////////////////////////////////////////////
// モジュール名 setLogHeaderStrF
// 処理概要     ログCSVのヘッダーに "変数名=値" を追記する (float用)
// 引数         name: 変数名 value: 値
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void setLogHeaderStrF(char *name, float value)
{
    char headerStr[64];

    snprintf((char *)headerStr, sizeof(headerStr), "%s=%4.2f,", name, (double)value);
    strncat((char *)columnTitle, (char *)headerStr, sizeof(columnTitle) - strlen((char *)columnTitle) - 1);
}
static void setLogHeaderStrFPrecision(char *name, float value, unsigned precision)
{
	char headerStr[96];
	snprintf(headerStr, sizeof(headerStr), "%s=%.*f,", name, (int)precision, (double)value);
	strncat(columnTitle, headerStr, sizeof(columnTitle) - strlen(columnTitle) - 1);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 setLogHeaderStrS
// 処理概要     ログCSVのヘッダーに "変数名=文字列" を追記する
// 引数         name:変数名 value:文字列値
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void setLogHeaderStrS(char *name, const char *value)
{
	char headerStr[96];

	snprintf(headerStr, sizeof(headerStr), "%s=%s,", name, value);
	strncat(columnTitle, headerStr, sizeof(columnTitle) - strlen(columnTitle) - 1);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 createDir
// 処理概要     ホームディレクトリに指定されたディレクトリが存在しなければ作成する
// 引数         ディレクトリ名
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void createDir(char *dirName)
{
	FRESULT fresult;		// f_write status
	DIR dir;         // Directory
	FILINFO fno; // File Info
	uint8_t exist = 0;

	fresult = f_opendir(&dir, "/"); // directory open
	if (fresult == FR_OK)
	{
		do
		{
			f_readdir(&dir, &fno);
			if (strcmp(fno.fname, dirName) == 0)
			{
				exist = 1; // dirNameディレクトリが存在する
				break;
			}
		} while (fno.fname[0] != 0); // ファイルの有無を確認

		if (!exist)
		{
			// dirNameディレクトリが存在しない場合は作成する
			f_mkdir(dirName);
		}
	}
	f_closedir(&dir); // 関数を抜ける前に必ずディレクトリを閉じる
}
/////////////////////////////////////////////////////////////////////
// モジュール名 send8bit
// 処理概要     8bit変数をアクティブバッファに送る
// 引数         変換する8bit変数
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void send8bit(uint8_t data)
{
	(void)logBufferWriterAppendU8(&logBufferWriter, data);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 send16bit
// 処理概要     16bit変数を1バイトごとに分割してアクティブバッファに送る
// 引数         変換する16bit変数
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void send16bit(uint16_t data)
{
	(void)logBufferWriterAppendU16(&logBufferWriter, data);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 send32bit
// 処理概要     32bit変数を1バイトごとに分割してアクティブバッファに送る
// 引数         変換する32bit変数
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void send32bit(uint32_t data)
{
	(void)logBufferWriterAppendU32(&logBufferWriter, data);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 logSendFloat
// 処理概要     floatをIEEE-754の生ビットとして32bit送信する
// 引数         送信するfloat値
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void logSendFloat(float value)
{
	union
	{
		float f;
		uint32_t i;
	} ftoi;

	ftoi.f = value;
	send32bit(ftoi.i);
}

/////////////////////////////////////////////////////////////////////
// モジュール名 sdRepairSparseSettings
// 処理概要     欠落・範囲外の設定項目を既定値で補う
// 引数         values: 設定値, present: 読込成否, defaults: 既定値, minimums/maximums: 範囲, count: 項目数
// 戻り値       true: 補修あり false: 補修なし
/////////////////////////////////////////////////////////////////////
bool sdRepairSparseSettings(int *values, const bool *present,
	const int *defaults, const int *minimums, const int *maximums, size_t count)
{
	bool repaired = false;
	for (size_t i = 0U; i < count; i++)
	{
		if (!present[i] || values[i] < minimums[i] || values[i] > maximums[i])
		{
			values[i] = defaults[i];
			repaired = true;
		}
	}
	return repaired;
}


/////////////////////////////////////////////////////////////////////
// モジュール名 logStorageCanRead
// 処理概要     保存キューと一時ファイルが停止時読込へ切替可能か確認する
// 引数         なし
// 戻り値       true: 切替可能 false: 保存処理中
/////////////////////////////////////////////////////////////////////
bool logStorageCanRead(void)
{
    return !modeLOG && !logTempOpen && logBufferWriter.queued == 0U;
}
