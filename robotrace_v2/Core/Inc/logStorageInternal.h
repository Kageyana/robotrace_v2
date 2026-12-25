#ifndef LOG_STORAGE_INTERNAL_H_
#define LOG_STORAGE_INTERNAL_H_

// SDcard.cとlogSource.c専用の内部ヘッダ。
// 保存と読込だけで共有する停止時検証・作業領域の契約。外部モジュールから使用しない。
//====================================//
// インクルード
//====================================//
#include "logBinary.h"
#include "log_schema.h"
#include "ff.h"

// 保存と停止中読込で共用するI/O領域の寸法。書込キューの実装はSDcard.c内に置く。
#define LOG_BUFFER_SECTOR_SIZE_BYTES 512U
#define LOG_BUFFER_SIZE_BYTES (4U * LOG_BUFFER_SECTOR_SIZE_BYTES)
// 走行中のSD書込の遅れを吸収する本数。記入中の1本を除く5本、PATH系の記録が最も密な区間で約90 ms分をためられる。
#define LOG_BUFFER_COUNT 6U
// 停止後の計画XY補完とログ送信で使う範囲[B]。走行中の本数とは独立に保つ。
#define LOG_PATCH_BYTES 6144U

#define LOG_COLUMN_TITLE_BUFFER_SIZE 4096U
typedef union {
    uint8_t logging[LOG_BUFFER_COUNT][LOG_BUFFER_SIZE_BYTES];
    struct { uint8_t input[4096]; } stopped;
    uint8_t patch[LOG_PATCH_BYTES];
} LogIoMemory;
//====================================//
// グローバル変数の宣言、定義
//====================================//
extern LogIoMemory logIoMemory;
extern char columnTitle[LOG_COLUMN_TITLE_BUFFER_SIZE];

#define LOG_SCHEMA_STORED(type, name, fmt, expr) "S," #type "," #name "," fmt "\n"
#define LOG_SCHEMA_DERIVED(type, name, fmt, expr) "D," #type "," #name "," fmt "\n"
enum { LOG_SCHEMA_TEXT_BYTES = sizeof(LOG_FIELD_LIST(LOG_SCHEMA_STORED, LOG_SCHEMA_DERIVED)) - 1U };
enum { LOG_LINE_SCHEMA_TEXT_BYTES = sizeof(LOG_FIELD_LIST_LINE(LOG_SCHEMA_STORED, LOG_SCHEMA_DERIVED)) - 1U };
extern const char logSchemaText[LOG_SCHEMA_TEXT_BYTES + 1U];
extern const char logLineSchemaText[LOG_LINE_SCHEMA_TEXT_BYTES + 1U];
#undef LOG_SCHEMA_STORED
#undef LOG_SCHEMA_DERIVED
#define LOG_COLUMN_ADD(type, name, fmt, expr) + 1U
enum { LOG_BINARY_COLUMNS = 0 LOG_FIELD_LIST(LOG_COLUMN_ADD, LOG_COLUMN_ADD) };
enum { LOG_LINE_BINARY_COLUMNS = 0 LOG_FIELD_LIST_LINE(LOG_COLUMN_ADD, LOG_COLUMN_ADD) };
#undef LOG_COLUMN_ADD
_Static_assert(sizeof(logSchemaText) - 1U <= LOG_BINARY_SCHEMA_MAX_BYTES, "schema description too large");
_Static_assert(LOG_BINARY_COLUMNS <= LOG_BINARY_MAX_COLUMNS, "too many log columns");
_Static_assert(LOG_LINE_SCHEMA_TEXT_BYTES <= LOG_BINARY_SCHEMA_MAX_BYTES, "line schema description too large");
_Static_assert(LOG_LINE_BINARY_COLUMNS <= LOG_BINARY_MAX_COLUMNS, "too many line log columns");
typedef struct {
    const char *text;
    uint16_t textBytes, recordBytes, columns;
    bool lineTrace;
} LogStorageSchema;
extern const LogStorageSchema logPathSchema, logLineSchema;
typedef struct
{
	bool closureValid;
	bool goalMarkerOnsetValid;
	bool distanceScaleVerified;
	int32_t goalMarkerOnset_p;
	int32_t distanceScaleError_p;
	float goalMarkerX_mm;
	uint8_t reason;
} PrimaryRouteValidation;

// 保存処理が固定した状態。読込検証ではNULLを渡し、一次経路判定を行わない。
typedef struct {
    bool writeFailed, imuCalibrationValid;
    uint16_t imuCalibrationSamples, imuCalibrationReadErrors;
} LogSaveCheck;

//====================================//
// プロトタイプ宣言
//====================================//
bool logStorageCanRead(void);
uint32_t logStorageSchemaCrc(void);
uint32_t logStorageSchemaCrcFor(const LogStorageSchema *schema);
const LogStorageSchema *logStorageSchemaForHeader(const LogBinaryHeader *header);
bool logStorageReadContainerHeader(FIL *file, uint16_t number, LogBinaryHeader *header);
bool logStorageScanRecords(FIL *file, const LogBinaryHeader *header, const LogSaveCheck *saved,
    PrimaryRouteValidation *validation, uint32_t *dataCrc);
#endif
