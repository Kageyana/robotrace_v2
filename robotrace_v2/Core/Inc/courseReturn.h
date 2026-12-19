#ifndef COURSE_RETURN_H_
#define COURSE_RETURN_H_
//====================================//
// インクルード
//====================================//
#include <stdbool.h>
#include <stdint.h>
//====================================//
// 調整パラメータ
//====================================//
// 座標はスタートマーカー検出時の車軸位置を原点とし、s=その時の機体前方、n=右方向[mm]。
// 競技規定ではゴールラインはスタートラインの1m後方の同じ直線上にあり、前後25cmも直線。
#define COURSE_RETURN_ENABLED_DEFAULT false // 自動帰還の既定値[false:無効、true:有効]。
#define COURSE_RETURN_GOAL_TO_START_MM 1000.0F // ゴールマーカーからスタートマーカーまでの距離[mm]。競技規定値。
#define COURSE_RETURN_CAPTURE_S_MM (-640.0F) // 白線へ垂直に進入する前後位置[mm]。規定コースはゴール～スタート間。自宅コースの曲率変化点(-790)とゴールマーカー(-494)の中間。実機の前後誤差は±150mm程度あり、マーカーは捕捉条件で除く。
#define COURSE_RETURN_APPROACH_OFFSET_MM 250.0F // 垂直進入を始める白線からの横距離[mm]。内側の別ラインとの余裕と、白線手前の余裕の兼ね合い。
#define COURSE_RETURN_INTERIOR_MIN_MM 50.0F // 走行軌跡の距離平均横位置がこれ以上なら、その側をコース内側として進入する[mm]。未満なら停止位置の側。
#define COURSE_RETURN_CAPTURE_GATE_MM 250.0F // 白線捕捉を受け付ける推定白線からのセンサー横距離[mm]。外側の白線は無視する。
#define COURSE_RETURN_SEEK_OVERSHOOT_MM 350.0F // 推定白線の反対側へこの横距離を越えても未捕捉なら中止する[mm]。
#define COURSE_RETURN_SENSOR_FORWARD_MM 95.0F // 車軸から中央ラインセンサー受光中心までの実測前方距離[mm]。
#define COURSE_RETURN_STOP_BEFORE_START_MM 150.0F // スタートマーカー手前の停止位置[mm]。マーカーセンサー基準。
#define COURSE_RETURN_GOAL_ANCHOR_TOL_MM 200.0F // 規定のゴール位置からこの範囲で検出した右マーカーだけで前後位置を補正する[mm]。
#define COURSE_RETURN_START_JUDGE_S_MM (-250.0F) // 推定位置がこれ以上で検出した右マーカーはスタート通過として中止する[mm]。間の右マーカーは無視する。
// スタート・ゴールゲートは規定で内のり幅400mm、白線上に置かれ、脚は白線から横200mmより外側にある。
// 移動経路が脚に近い横位置でゲート面（s=0、s=-GOAL_TO_START）を横切るときは、ゲート前後に経由点を置いて外側を回る。
#define COURSE_RETURN_GATE_CLEAR_N_MM 450.0F // 脚を避けて通る白線からの横距離[mm]。脚の内側200＋脚の太さ約30＋機体の半幅＋横の推定誤差約100。
#define COURSE_RETURN_GATE_BAND_MM 200.0F // ゲート面からこの前後範囲を脚の範囲とみなす[mm]。前後の推定誤差150＋脚の奥行き。
#define COURSE_RETURN_GATE_DETOUR_S_MM 300.0F // 経由点を置くゲート面からの前後距離[mm]。GATE_BAND_MMより大きくする。
#define COURSE_RETURN_WAYPOINT_PASS_MM 50.0F // 経由点を通過したとみなす距離[mm]。
#define COURSE_RETURN_MAX_START_DISTANCE_MM 8000.0F // 帰還を開始する推定位置から進入点までの経路長の上限[mm]。
#define COURSE_RETURN_NAV_EXTRA_MM 1000.0F // 進入点までの移動距離上限へ加える余裕[mm]。上限は直線距離×1.5＋本値。
#define COURSE_RETURN_ARRIVE_MM 20.0F // 進入点到着とみなす距離[mm]。

#define COURSE_RETURN_NAV_SPEED_MPS 1.3F // 進入点までの移動速度[m/s]。
#define COURSE_RETURN_SEEK_SPEED_MPS 0.6F // 白線へ垂直に進入する速度[m/s]。
#define COURSE_RETURN_TRACE_SPEED_MPS 0.6F // 白線追従の速度[m/s]。
#define COURSE_RETURN_ACCEL_MPS2 1.0F // 速度指令の加減速度上限[m/s^2]。1msごとに適用する。
#define COURSE_RETURN_MIN_SPEED_MPS 0.08F // 停止位置の手前で保つ最低速度[m/s]。極低速で車輪が止まるのを避ける。
#define COURSE_RETURN_PIVOT_ANGLE_DEG 30.0F // 方位誤差がこれを超える間は前進せず旋回する[deg]。

#define COURSE_RETURN_HEADING_GAIN 4.0F // 方位誤差から目標角速度を作る比例ゲイン[(deg/s)/deg]。
#define COURSE_RETURN_YAW_RATE_MAX_DPS 240.0F // 移動・垂直旋回の目標角速度上限[deg/s]。
#define COURSE_RETURN_PIVOT_RATE_MIN_DPS 30.0F // その場旋回で許容誤差の外に保つ目標角速度の下限[deg/s]。
#define COURSE_RETURN_ARC_SPEED_MPS 0.15F // 白線捕捉後、スタート方向へ曲がる円弧の速度[m/s]。
#define COURSE_RETURN_ARC_RADIUS_MM 80.0F // 円弧の半径[mm]。端素子（前方76mm）が白線に入った時の車軸から白線中央までの距離。
#define COURSE_RETURN_ARC_CAPTURE_DEG 20.0F // 円弧の終盤で白線捕捉を受け付けるスタート方向からの方位誤差[deg]。
#define COURSE_RETURN_HEADING_TOL_DEG 3.0F // 垂直旋回の完了とみなす方位誤差[deg]。
#define COURSE_RETURN_SETTLE_RATE_DPS 30.0F // 旋回完了とみなす角速度上限[deg/s]。
#define COURSE_RETURN_SETTLE_MS 100U // 旋回・停止の完了条件の連続時間[ms]。
#define COURSE_RETURN_SWEEP_WINDOW_DEG 40.0F // 左右探索で白線捕捉を受け付けるスタート方向からの方位誤差[deg]。
#define COURSE_RETURN_SWEEP_DEG 40.0F // 白線方向で未捕捉の場合に左右へ探す方位幅[deg]。
#define COURSE_RETURN_SWEEP_RATE_DPS 60.0F // 白線探索旋回の角速度[deg/s]。

#define COURSE_RETURN_LINE_TH 2000U // 白線とみなすラインセンサー値[正規化AD値]。
#define COURSE_RETURN_SEEK_STRIPE_GAP_MM 8.0F // 垂直進入で白素子なしがこの距離続いたら、ひと続きの白帯の記録を消す[mm]。
#define COURSE_RETURN_CROSS_LINE_COUNT 6U // 追従中にクロスラインとみなしマーカーを無視する素子数[個]。
#define COURSE_RETURN_LINE_MAX_WHITE 4U // 円弧・探索で白線とみなす白素子数の上限[個]。床や板の縁（片側が一様に明るい）を除く。
#define COURSE_RETURN_WIDE_WHITE_MM 50.0F // 追従中に白素子がクロスライン相当以上のまま進んだら白線外とみなす距離[mm]。クロスラインは幅19mm。
#define COURSE_RETURN_WIDE_WHITE_MS 300U // 同じ状態が停止中も含めて続いたら白線外とみなす時間[ms]。
#define COURSE_RETURN_TRACE_HEADING_MAX_DEG 60.0F // 追従中の推定方位がスタート方向からこれを超えたら中止する[deg]。
#define COURSE_RETURN_TRACE_SETTLE_MS 200U // 白線捕捉後に速度0でライン中央へ合わせる時間[ms]。
#define COURSE_RETURN_LINE_LOST_MS 100U // 追従中に全素子が暗部のまま続いたら中止する時間[ms]。閾値はemergencyStop.hと共通。
#define COURSE_RETURN_MARKER_CONFIRM_MM 8.0F // 右マーカーと判定する連続反応距離[mm]。
#define COURSE_RETURN_MARKER_RELEASE_MM 30.0F // 右マーカー判定後、次の判定を許可する非反応距離[mm]。

#define COURSE_RETURN_TIMEOUT_MS 60000U // 帰還開始から完了までの上限時間[ms]。
#define COURSE_RETURN_STALL_MS 1000U // 補正出力が上限のまま左右エンコーダが止まっていれば中止する時間[ms]。
#define COURSE_RETURN_BOOST_STEP 1.0F // 指令の半分未満しか動かない間に加える出力の増分[正規化指令/ms]。
#define COURSE_RETURN_BOOST_DECAY 0.25F // 指令の半分以上動いた後に補正出力を減らす量[正規化指令/ms]。
#define COURSE_RETURN_BOOST_OVER_DECAY 4.0F // 指令を超えて動いた間に補正出力を減らす量[正規化指令/ms]。
#define COURSE_RETURN_YAW_BOOST_MAX 600.0F // その場旋回の静止摩擦補正の上限[正規化指令]。角速度PID出力へ加算する。
#define COURSE_RETURN_SPEED_BOOST_MAX 400.0F // 低速前進の静止摩擦補正の上限[正規化指令]。速度PID出力へ加算する。
#define COURSE_RETURN_STOP_HOLD_MS 1000U // 停止位置で平均速度0を検出後、速度目標0のPID出力を保持する時間[ms]。
//====================================//
// シンボル定義
//====================================//
typedef enum {
	COURSE_RETURN_IDLE = 0,
	COURSE_RETURN_NAV,        // 進入点へ移動
	COURSE_RETURN_FACE_LINE,  // 白線へ垂直に向く
	COURSE_RETURN_SEEK,       // 白線へ垂直に進入
	COURSE_RETURN_ARC,        // センサー前方距離を半径とする円弧でスタート方向へ曲がる
	COURSE_RETURN_SWEEP,      // 白線方向で左右探索
	COURSE_RETURN_TRACE,      // 低速白線追従
	COURSE_RETURN_HOLD,       // 停止保持
	COURSE_RETURN_DONE,
	COURSE_RETURN_FAILED
} CourseReturnPhase;

typedef enum {
	COURSE_RETURN_FAIL_NONE = 0,
	COURSE_RETURN_FAIL_CANCEL,
	COURSE_RETURN_FAIL_TIMEOUT,
	COURSE_RETURN_FAIL_STUCK,
	COURSE_RETURN_FAIL_NAV_DISTANCE,
	COURSE_RETURN_FAIL_NO_LINE,
	COURSE_RETURN_FAIL_LINE_LOST,
	COURSE_RETURN_FAIL_IMU,
	COURSE_RETURN_FAIL_START_PASSED,
	COURSE_RETURN_FAIL_OFF_LINE      // 追従中に床・板の縁など白線以外を追った
} CourseReturnFail;

typedef enum {
	COURSE_RETURN_START_OK = 0,
	COURSE_RETURN_START_DISABLED,
	COURSE_RETURN_START_NOT_COURSE_OUT, // 帰還対象外の停止要因
	COURSE_RETURN_START_NO_ORIGIN,
	COURSE_RETURN_START_IMU,
	COURSE_RETURN_START_LINE_CALIB,
	COURSE_RETURN_START_TOO_FAR
} CourseReturnStartResult;
//====================================//
// グローバル変数の宣言、定義
//====================================//

//====================================//
// プロトタイプ宣言
//====================================//
bool courseReturnIsEnabled(void);
void courseReturnSetEnabled(bool enabled);
void courseReturnStartTracking(void);
void courseReturnStopTracking(void);
void courseReturnUpdatePose1ms(int16_t pulse, float gyroZ_dps);
CourseReturnStartResult courseReturnCanBegin(uint8_t stopReason);
CourseReturnStartResult courseReturnBegin(uint8_t stopReason);
void courseReturnControl1ms(void);
void courseReturnRequestAbort(void);
bool courseReturnIsActive(void);
CourseReturnPhase courseReturnGetPhase(void);
CourseReturnFail courseReturnGetFail(void);
const char *courseReturnPhaseName(CourseReturnPhase phase);
const char *courseReturnFailName(CourseReturnFail fail);
const char *courseReturnStartResultName(CourseReturnStartResult result);
#endif // COURSE_RETURN_H_
