#ifndef RUN_MEMORY_H_
#define RUN_MEMORY_H_

//====================================//
// インクルード
//====================================//
#include <stdbool.h>
#include <stdint.h>

#define OPT_BUFF_SIZE 1000
#define PATH_ROUTE_MAX_POINTS 2000U // 20mm間隔で39.7mまでの一次経路とゴール延長を60KiB内に保持する。
#define PATH_MARKER_CAPACITY 192U // 一次経路から登録するマーカーの上限[件]。
#define RUN_MEMORY_MAX_BYTES (60U * 1024U) // DISTANCE/PATHで共用する静的RAMの上限[byte]。

typedef struct
{
	int16_t ROC;
	float boostSpeed;
} AnalysisData;

typedef struct
{
	int32_t distance;	// 一次走行の距離[pulse]。小さい順に並ぶ
	int16_t indexPPAD;	// 対応する速度計画の番号
	int16_t type;		// LEFTMARKERまたはCROSSLINE
} EventPos;

typedef struct
{
	int16_t x_mm;
	int16_t y_mm;
	int16_t heading_cdeg;
	union
	{
		uint16_t speed_cms;       // 実走行経路の速度[0.01m/s]。
		uint16_t sourceRadius_mm; // 基準経路の丸め前曲率半径[mm]。0は未設定。
	};
} RoutePoint;

_Static_assert(sizeof(RoutePoint) == 8U, "RoutePoint must remain 8 bytes");

typedef struct
{
	float x_mm;
	float y_mm;
} PathSourcePoint;

_Static_assert(sizeof(PathSourcePoint) == sizeof(RoutePoint),
	"Source XY scratch must share the drive route storage");

typedef struct
{
    uint16_t routeIndex;
    uint16_t arcMm;
    int16_t x_mm;
    int16_t y_mm;
    uint8_t type;
    uint8_t reserved;
} PathMarkerAnchor;

typedef struct
{
    int16_t x_mm;
    int16_t y_mm;
    uint16_t valid;
} PathWhitePoint;

typedef struct
{
	float v2Max[OPT_BUFF_SIZE];
	float rocAbsSum[OPT_BUFF_SIZE];
	uint16_t rocCnt[OPT_BUFF_SIZE];
	uint16_t longOnCount[OPT_BUFF_SIZE];
	uint16_t latOnCount[OPT_BUFF_SIZE];
	float risk[OPT_BUFF_SIZE];
	float riskExpanded[OPT_BUFF_SIZE];
	float v3[OPT_BUFF_SIZE];
} SlipAnalysisMemory;

// DISTANCE計画とSLIP解析は同時使用する。PATH経路とは停止中に切り替える。
typedef union
{
	struct
	{
		AnalysisData ppad[OPT_BUFF_SIZE];
		EventPos markers[OPT_BUFF_SIZE];
		SlipAnalysisMemory slip;
	} distance;
	struct
	{
		RoutePoint line[PATH_ROUTE_MAX_POINTS];
		union
		{
			RoutePoint drive[PATH_ROUTE_MAX_POINTS];
			// 停止中の生成だけに使用し、半径確定後に実走行経路へ切り替える。
			PathSourcePoint sourceXY[PATH_ROUTE_MAX_POINTS];
		};
		uint16_t arcMm[PATH_ROUTE_MAX_POINTS];
		uint8_t flags[PATH_ROUTE_MAX_POINTS];
		PathMarkerAnchor markers[PATH_MARKER_CAPACITY];
		PathWhitePoint white[PATH_ROUTE_MAX_POINTS];
	} path;
} RunMemory;

_Static_assert(sizeof(RunMemory) <= RUN_MEMORY_MAX_BYTES,
    "RunMemory must fit in the 60 KiB shared RAM budget");

typedef enum
{
	RUN_MEMORY_NONE = 0,
	RUN_MEMORY_DISTANCE,
	RUN_MEMORY_PATH
} RunMemoryOwner;

//====================================//
// グローバル変数の宣言、定義
//====================================//
extern RunMemory runMemory;
// 解析元は型付きbin読込とし、CSV行バッファは持たない。
extern RunMemoryOwner runMemoryOwner;

//====================================//
// プロトタイプ宣言
//====================================//
bool runMemoryPrepare(RunMemoryOwner owner);

#endif
