#ifndef COURSEANALYSIS_H_
#define COURSEANALYSIS_H_
//====================================//
// インクルード
//====================================//
#include "runMemory.h"
#include "speedParameters.h"
#include "encoder.h"
#include "stdlib.h"
#include "math.h"
#include <stdbool.h>
//====================================//
// シンボル定義
//====================================//
#define CALCDISTANCE 50				// 距離解析ステップ[mm]
#define MACHINEACCELE 3.4F			// 全速度群の加速度の既定値[m/s^2]。有効なSD値を優先する。
#define MACHINEDECREACE 3.0F		// 全速度群の減速度の既定値[m/s^2]。有効なSD値を優先する。

#define BOOST_NONE 0				// 1次走行
// モード番号1は廃止済み。既存ログの他モード番号を変えないため再利用しない。
#define BOOST_DISTANCE 2			// 距離基準2次走行
#define BOOST_SHORTCUT 3			// ショートカット2次走行
#define BOOST_PATH_REPLAY 4			// 一次走行経路のセンサレス再走行
#define BOOST_PATH_CURVE 5			// 仮想ラインの曲率に応じた可変速経路走行
#define BOOST_SHORTCUT_CURVE 6		// 一次曲率で速度を決めるショートカット経路走行

/////////////////////////////////////////////////////////////////////
// モジュール名 isPathRunMode
// 処理概要     共通の経路追従制御を使用する走行モードか判定する
// 引数         mode: 走行モード番号
// 戻り値       true: 経路走行 false: その他
/////////////////////////////////////////////////////////////////////
static inline bool isPathRunMode(uint8_t mode)
{
    return mode == BOOST_PATH_REPLAY || mode == BOOST_SHORTCUT || mode == BOOST_PATH_CURVE ||
        mode == BOOST_SHORTCUT_CURVE;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 isSupportedRunMode
// 処理概要     廃止した番号と未定義値を除き現行の走行モードか判定する
// 引数         mode: 走行モード番号
// 戻り値       true: 現行モード false: 廃止または未定義
/////////////////////////////////////////////////////////////////////
static inline bool isSupportedRunMode(uint8_t mode)
{
    return mode == BOOST_NONE || mode == BOOST_DISTANCE ||
        isPathRunMode(mode);
}

#define SEARCHRANGE 150				// 距離補正時の距離検索範囲[mm]

#define SHORTCUTWINDOW 4			// ショートカットコース生成時の移動平均サンプル数

#define ROC_STRAIGHT_TH 2800.0F		// 直線とみなす曲率半径の閾値[mm]
#define ROC_STRAIGHT_MAX 3000.0F		// 直線とみなす曲率半径の閾値[mm]
#define LATERAL_ACCEL_MIN_RADIUS_MM 100	// 横加速度から旋回速度を求めるときの曲率半径の下限[mm]。競技規定の最小半径。値↓で急カーブの下限速度が低下
#define LATERAL_ACCEL_HIGH_RADIUS_MM 300	// *LatAccelをそのまま使う曲率半径の下限[mm]。これより小さい半径は*LatAccelR100との間を補間する。値↑でR100用の値が効く範囲が広がる

// 速度計画用ROCの調整パラメータ。停止中の解析だけに適用する。
#define PLAN_ROC_FILTER_MIN_RADIUS_MM 700.0F // 窓内すべてがこの半径以上のときだけ符号付き曲率を平均する[mm]。
#define PLAN_ROC_FILTER_POINTS 5U // DISTANCEの中央前後2点の対称窓[点]。50mm区間を5点、合計250mm。
_Static_assert(PLAN_ROC_FILTER_POINTS >= 3U && PLAN_ROC_FILTER_POINTS % 2U == 1U,
    "Planning ROC window must be odd and contain at least three points");

// 3次走行用スリップ解析(2次ログ)の調整用定数
#define CA_SLIP_ON_MIN_SAMPLES 1U		// 区間リスクへ反映する最小フラグON記録数[件]。ログは距離基準で時間率ではない。
#define CA_SLIP_MAX_SPEED_MPS 10.0F	// 既定の機体安全上限[m/s]をSLIP増速後にも適用する
#define CA_SLIP_FRAC_FULL 0.60f			// risk=1.0とみなすスリップ割合(値↑でフルリスク到達しにくく減速弱、例:0.60→0.70)
#define CA_SLIP_EXPAND_1 0.50f			// 近傍拡張係数(±1)(値↑で周辺にもリスク拡散→減速範囲広、例:0.25→0.40)
#define CA_SLIP_EXPAND_2 0.25f			// 近傍拡張係数(±2)(値↑で遠方へも拡散→減速範囲広、例:0.25→0.40)
#define CA_SLIP_DOWN_RISK 0.20f			// riskに応じた基本減速ゲイン(値↑で減速強、例:0.20→0.30)
#define CA_SLIP_DOWN_LONG_EXTRA 0.01f	// 縦スリップ追加減速(値↑で縦スリップ時の減速強、例:0.01→0.02)
#define CA_SLIP_DOWN_LAT_EXTRA 0.3f		// 横スリップ追加減速(値↑で横スリップ時の減速強、例:0.10→0.15)
#define CA_SLIP_MIN_SCALE 0.80f			// 最小スケール(減速下限)(値↑で下限が高くなり減速弱、値↓で減速強)
#define CA_SLIP_UP_STRAIGHT 0.05f		// 直線での微増速(値↑で増速強、例:0.09→0.12)
#define CA_SLIP_UP_CURVE 0.05f			// カーブでの微増速(値↑で増速強、例:0.05→0.08)

// 距離補正関連の定数
#define STRAIGHT_WINDOW_MM			150		// 直線判定に用いる距離窓[mm]
#define STRAIGHT_RATIO_THRESHOLD	0.80f	// 直線率の閾値
// マーカーで補正してよいずれの上限。二次走行の車輪距離は一次より長く出るので、長い側だけ走行距離に応じて広げる
#define CORR_LIMIT_BASE_MM			60		// 長い側・短い側とも、補正直後の上限[mm]。短い側は前回の補正で引いた量を足す
#define CORR_LIMIT_LONG_PCT			10		// 長い側で、前回の補正からの走行距離に対する増分[%]
#define CORR_LIMIT_LONG_MAX_MM		400		// 長い側の上限の最大値[mm]。値↑で探索する範囲も広がる
#define CORR_STEP_MAX_MM			200		// 1回あたりの最大補正量[mm]
#define FAILSAFE_MISS_MAX			2		// 補正失敗回数の閾値
#define FAILSAFE_SPEED_SCALE		0.85f	// フェイルセーフ時の速度倍率
#define MARKER_INDEX_DEV_NORMAL		24		// 通常補正時に許容するoptimalIndex近傍幅
#define MARKER_INDEX_DEV_CROSS		32		// クロス補正時に許容するoptimalIndex近傍幅
#define MARKER_INDEX_JUMP_CROSS_MAX	16		// クロス補正時の1回あたり最大indexジャンプ

// #define WRITE_BOOSTSPEED_LOG 	 // 速度計画ログを書き出すかどうかのフラグ

// ファイル名
#define FILENAME_ANALYSIS_NUMBER "analysis"

typedef struct
{
	float x;
	float y;
	float w;
} Courseplot;
//====================================//
// グローバル変数の宣言、定義
//====================================//
// 2次走行関係
extern uint8_t optimalTrace;
extern uint16_t optimalIndex;
extern int16_t numPPADarry;
extern int16_t numPPAMarry;
extern int16_t indexSC;
extern float boostSpeed;
extern int32_t DistanceOptimal;
extern int16_t analyzedNumber;
extern int16_t analyzedSlipSourceNumber;
extern int32_t encTotalOptimal;
extern int32_t straightMeter;
extern bool straightState;
extern bool straightMarkerPending;
extern uint8_t straightMarkerPendingLog;

// 解析関係
#define PPAD (runMemory.distance.ppad)
#define markerPos (runMemory.distance.markers)
extern Courseplot xycie;
//====================================//
// プロトタイプ宣言
//====================================//
float calcROC(int16_t velo, float angvelo, float dt);
float filterPlanningCurvature(const float *curvature, uint16_t count);
uint16_t filteredRocMmForLog(uint8_t mode, uint16_t index);
void saveLogNumber(int16_t fileNumber);
void getLogNumber(void);
int16_t readLogDistance(int logNumber);
int16_t readLogDistanceSlip(int16_t baseLogNumber, int16_t slipLogNumber,
	void (*progress)(const char *stage, uint32_t lineNo));
float asignVelocity(SpeedTableId table, int16_t ROC);
int16_t calcXYcies(int logNumber);
void calcXYcie(int64_t totalPulseSum, float angleDeg);
void clearXYcie(void);
void processMarkerEvent(void);
void clearMarkerProcessState(void);

#endif // COURSEANALYSIS_H_
