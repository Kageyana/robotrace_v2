//====================================//
// インクルード
//====================================//
#include "courseReturn.h"
#include "main.h"
#include <math.h>
#include <stdlib.h>
//====================================//
// グローバル変数の宣言、定義
//====================================//
#define COURSE_RETURN_DEG_TO_RAD (3.14159265F / 180.0F) // 角度変換係数[rad/deg]
#define COURSE_RETURN_RAD_TO_DEG (180.0F / 3.14159265F) // 角度変換係数[deg/rad]
#define COURSE_RETURN_STALL_PULSE 2 // 左右エンコーダ増分の絶対値和がこれ未満なら停止とみなす[pulse/ms]
#define COURSE_RETURN_MOTION_SPEED_MPS 0.03F // 移動指令中とみなす速度指令[m/s]
#define COURSE_RETURN_MOTION_YAW_DPS 20.0F // 移動指令中とみなす目標角速度[deg/s]
#define COURSE_RETURN_SWEEP_STEP_TOL_DEG 2.0F // 探索旋回の折返しとみなす方位誤差[deg]
#define COURSE_RETURN_NAV_POINTS 4U // 移動の目標点数。ゲートを避ける経由点最大3個＋進入点

// 停止位置から進入点までの移動経路。最後の点が進入点。
typedef struct {
	float s_mm[COURSE_RETURN_NAV_POINTS];
	float n_mm[COURSE_RETURN_NAV_POINTS];
	float restAfter_mm[COURSE_RETURN_NAV_POINTS]; // その点から進入点までの経路長[mm]
	bool brakeAt[COURSE_RETURN_NAV_POINTS]; // その点の手前で減速する（曲がり角が大きい経由点と進入点）
	uint8_t count;
	float length_mm; // 停止位置から進入点までの経路長[mm]
} CourseReturnRoute;

static bool courseReturnEnabled = COURSE_RETURN_ENABLED_DEFAULT; // 初期化と発進前の設定画面で更新する

// 1ms割り込みとメイン処理で共有する。ポーズはTIM6割り込み内だけで更新する。
static volatile bool tracking = false;          // スタートマーカー基準の自己位置を積分中
static volatile CourseReturnPhase phase = COURSE_RETURN_IDLE;
static volatile CourseReturnFail failReason = COURSE_RETURN_FAIL_NONE;
static volatile bool abortRequest = false;
static bool startMarkerReached = false;
static float poseS_mm, poseN_mm, poseHeading_deg; // 車軸位置[mm]と方位[deg、CW正、連続値]
static float runSumN_mm2, runTravel_mm; // 帰還前の軌跡の横位置×距離と移動距離。コース内側の判定に使う
static float yawBoost, speedBoost; // 静止摩擦補正[正規化指令]

static float speedCommand_mps;   // 加減速制限後の速度指令[m/s]
static float yawTarget_dps;      // 目標角速度[deg/s]
static int8_t approachSide;      // 進入側。+1:白線の右、-1:白線の左
static float faceHeading_deg;
static CourseReturnRoute navRoute; // 移動経路。開始時に作り、移動中は読むだけ
static uint8_t navIndex;           // 移動中に向かっている経路点
static float navTravel_mm, navLimit_mm, phaseTravel_mm;
static uint32_t elapsedMs, phaseMs, settleMs, stallMs, lineLostMs, stopHoldMs;
static uint8_t sweepStep;
static bool goalAnchored, markerActive, markerLatched, stopHolding;
static float markerRun_mm, markerGap_mm, markerOnsetS_mm;
static float wideWhite_mm; // 追従中に白素子が多いまま進んだ距離[mm]
static uint32_t wideWhiteMs; // 同じ状態の継続時間[ms]
static uint16_t seekMask; // 垂直進入中、ひと続きの白帯で一度でも白になった素子[bit i=sensor i]
static float seekDark_mm; // 垂直進入中、白素子なしで進んだ距離[mm]
//====================================//
// プロトタイプ宣言
//====================================//
static float wrapDeg(float angle);
static float clampAbs(float value, float limit);

/////////////////////////////////////////////////////////////////////
// モジュール名 wrapDeg
// 処理概要     角度を-180～180degへ正規化する
// 引数         angle: 角度[deg]
// 戻り値       正規化した角度[deg]
/////////////////////////////////////////////////////////////////////
static float wrapDeg(float angle)
{
	angle = fmodf(angle + 180.0F, 360.0F);
	if (angle < 0.0F) angle += 360.0F;
	return angle - 180.0F;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 clampAbs
// 処理概要     値を±limitへ制限する
// 引数         value: 対象値、limit: 絶対値上限（0以上）
// 戻り値       制限後の値
/////////////////////////////////////////////////////////////////////
static float clampAbs(float value, float limit)
{
	if (value > limit) return limit;
	if (value < -limit) return -limit;
	return value;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 brakeSpeed
// 処理概要     残り距離で停止できる速度を加速度上限から求める
// 引数         maxSpeed_mps: 速度上限[m/s]、remaining_mm: 停止位置までの距離[mm]
// 戻り値       速度目標[m/s]。残り距離0以下なら0
/////////////////////////////////////////////////////////////////////
static float brakeSpeed(float maxSpeed_mps, float remaining_mm)
{
	if (remaining_mm <= 0.0F) return 0.0F;
	const float speed = fminf(maxSpeed_mps, sqrtf(2.0F * COURSE_RETURN_ACCEL_MPS2 * remaining_mm * 0.001F));
	// 停止位置まで最低速度を保ち、到達後の減速は速度指令の加減速制限に任せる。
	return fmaxf(speed, fminf(COURSE_RETURN_MIN_SPEED_MPS, maxSpeed_mps));
}
/////////////////////////////////////////////////////////////////////
// モジュール名 rampSpeed
// 処理概要     速度指令を加減速度上限で目標へ近づけ、平均速度PIDへ渡す
// 引数         target_mps: 速度目標[m/s]。0以上
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void rampSpeed(float target_mps)
{
	const float step = COURSE_RETURN_ACCEL_MPS2 * 0.001F;
	if (target_mps > speedCommand_mps + step) speedCommand_mps += step;
	else if (target_mps < speedCommand_mps - step) speedCommand_mps -= step;
	else speedCommand_mps = target_mps;
	if (speedCommand_mps < 0.0F) speedCommand_mps = 0.0F;
	setTargetSpeed(speedCommand_mps);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 outputYaw
// 処理概要     平均速度PIDと角速度PIDに静止摩擦補正を加えて前進・旋回を出力する
// 引数         speed_mps: 速度目標[m/s]、yawRate_dps: 目標角速度[deg/s、CW正]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void outputYaw(float speed_mps, float yawRate_dps)
{
	rampSpeed(speed_mps);
	yawTarget_dps = yawRate_dps;
	setTargetAngularVelocity(yawRate_dps);
	motorControlYawRate();
	const float yawCommand = (float)yawRateCtrl.pwm + copysignf(yawBoost, yawRate_dps);
	motorCommandOutSynth(0, (int16_t)clampAbs((float)veloCtrl.pwm + speedBoost, 1000.0F),
		(int16_t)clampAbs(yawCommand, 1000.0F));
}
/////////////////////////////////////////////////////////////////////
// モジュール名 outputTrace
// 処理概要     平均速度PIDと通常ラインPIDで白線追従を出力する
// 引数         speed_mps: 速度目標[m/s]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void outputTrace(float speed_mps)
{
	rampSpeed(speed_mps);
	yawTarget_dps = 0.0F;
	motorCommandOutSynth(lineTraceCtrl.pwm, (int16_t)clampAbs((float)veloCtrl.pwm + speedBoost, 1000.0F), 0);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 updateBoost
// 処理概要     指令の半分未満しか動かない間は出力を増やし、動き出したら減らす。
//              4輪のその場旋回や極低速では、PID出力だけでは静止摩擦を越えないため
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void updateBoost(void)
{
	if (fabsf(yawTarget_dps) <= COURSE_RETURN_MOTION_YAW_DPS) yawBoost = 0.0F;
	else if (fabsf(imuVal.gyro.z) < 0.5F * fabsf(yawTarget_dps) || imuVal.gyro.z * yawTarget_dps < 0.0F)
		yawBoost = fminf(yawBoost + COURSE_RETURN_BOOST_STEP, COURSE_RETURN_YAW_BOOST_MAX);
	else if (fabsf(imuVal.gyro.z) > fabsf(yawTarget_dps)) yawBoost = fmaxf(yawBoost - COURSE_RETURN_BOOST_OVER_DECAY, 0.0F);
	else yawBoost = fmaxf(yawBoost - COURSE_RETURN_BOOST_DECAY, 0.0F);

	const float speed_mps = (float)encCurrentN / PULSE_MILLIMETER; // [mm/ms]=[m/s]
	if (speedCommand_mps <= COURSE_RETURN_MOTION_SPEED_MPS) speedBoost = 0.0F;
	else if (speed_mps < 0.5F * speedCommand_mps)
		speedBoost = fminf(speedBoost + COURSE_RETURN_BOOST_STEP, COURSE_RETURN_SPEED_BOOST_MAX);
	else if (speed_mps > speedCommand_mps) speedBoost = fmaxf(speedBoost - COURSE_RETURN_BOOST_OVER_DECAY, 0.0F);
	else speedBoost = fmaxf(speedBoost - COURSE_RETURN_BOOST_DECAY, 0.0F);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 headingRate
// 処理概要     方位誤差から目標角速度を求める
// 引数         error_deg: 目標方位-現在方位[deg]、limit_dps: 角速度上限[deg/s]
// 戻り値       目標角速度[deg/s]
/////////////////////////////////////////////////////////////////////
static float headingRate(float error_deg, float limit_dps)
{
	return clampAbs(COURSE_RETURN_HEADING_GAIN * error_deg, limit_dps);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 pivotRate
// 処理概要     その場旋回の目標角速度を求める。許容誤差の外では最低角速度を保ち、
//              静止摩擦補正が効かない低角速度で旋回が止まるのを防ぐ
// 引数         error_deg: 目標方位-現在方位[deg]、limit_dps: 角速度上限[deg/s]、tol_deg: 許容誤差[deg]
// 戻り値       目標角速度[deg/s]
/////////////////////////////////////////////////////////////////////
static float pivotRate(float error_deg, float limit_dps, float tol_deg)
{
	float rate = headingRate(error_deg, limit_dps);
	if (fabsf(error_deg) > tol_deg && fabsf(rate) < COURSE_RETURN_PIVOT_RATE_MIN_DPS)
		rate = copysignf(COURSE_RETURN_PIVOT_RATE_MIN_DPS, error_deg);
	return rate;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 countWhite
// 処理概要     白線閾値以上のラインセンサー数を数える
// 引数         なし
// 戻り値       白線閾値以上の素子数[個]
/////////////////////////////////////////////////////////////////////
static uint8_t countWhite(void)
{
	uint8_t count = 0U;
	for (uint8_t i = 0U; i < NUM_SENSORS; i++)
	{
		if (lSensorCari[i] >= COURSE_RETURN_LINE_TH) count++;
	}
	return count;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 whiteMask
// 処理概要     白線閾値以上のラインセンサーをビット列で取得する
// 引数         なし
// 戻り値       白素子のビット列[bit i=sensor i]
/////////////////////////////////////////////////////////////////////
static uint16_t whiteMask(void)
{
	uint16_t mask = 0U;
	for (uint8_t i = 0U; i < NUM_SENSORS; i++)
	{
		if (lSensorCari[i] >= COURSE_RETURN_LINE_TH) mask |= (uint16_t)(1U << i);
	}
	return mask;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 centerWhite
// 処理概要     中央4素子のいずれかが白線を検出しているか判定する
// 引数         なし
// 戻り値       true: 白線あり、false: なし
/////////////////////////////////////////////////////////////////////
static bool centerWhite(void)
{
	for (uint8_t i = 3U; i <= 6U; i++)
	{
		if (lSensorCari[i] >= COURSE_RETURN_LINE_TH) return true;
	}
	return false;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 lineShapeOk
// 処理概要     白線方向旋回で、中央付近だけが白い白線らしい反応か判定する。
//              床や板の縁は片側の端素子から一様に明るくなるため除く
// 引数         なし
// 戻り値       true: 白線らしい、false: 白線なし・床・縁
/////////////////////////////////////////////////////////////////////
static bool lineShapeOk(void)
{
	if (lSensorCari[0] >= COURSE_RETURN_LINE_TH || lSensorCari[NUM_SENSORS - 1U] >= COURSE_RETURN_LINE_TH) return false;
	return centerWhite() && countWhite() <= COURSE_RETURN_LINE_MAX_WHITE;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 allDark
// 処理概要     全10素子が完全逸脱の閾値未満か判定する
// 引数         なし
// 戻り値       true: 全素子暗部、false: いずれかが明部
/////////////////////////////////////////////////////////////////////
static bool allDark(void)
{
	for (uint8_t i = 0U; i < NUM_SENSORS; i++)
	{
		if (lSensorCari[i] >= STOP_TH_LINE_SENSOR_UNBRIGHT) return false;
	}
	return true;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 setPhase
// 処理概要     帰還の段階を切り替え、段階ごとの計時と距離を初期化する
// 引数         next: 次の段階
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void setPhase(CourseReturnPhase next)
{
	phase = next;
	phaseMs = 0U;
	settleMs = 0U;
	phaseTravel_mm = 0.0F;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 failReturn
// 処理概要     帰還を中止してモーター出力を0にする
// 引数         reason: 中止理由
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void failReturn(CourseReturnFail reason)
{
	failReason = reason;
	speedCommand_mps = 0.0F;
	yawTarget_dps = 0.0F;
	yawBoost = 0.0F;
	speedBoost = 0.0F;
	setTargetSpeed(0.0F);
	setTargetAngularVelocity(0.0F);
	motorCommandOut(0, 0);
	phase = COURSE_RETURN_FAILED;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 enterTrace
// 処理概要     白線捕捉後の追従段階へ移る。車軸は白線上とみなし横位置を0にする
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void enterTrace(void)
{
	lineTraceCtrl.Int = 0.0F;
	poseN_mm = 0.0F;
	markerActive = false;
	markerLatched = false;
	lineLostMs = 0U;
	wideWhite_mm = 0.0F;
	wideWhiteMs = 0U;
	setPhase(COURSE_RETURN_TRACE);
	outputTrace(0.0F);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 updateTraceMarker
// 処理概要     追従中の右マーカーを判定し、ゴールなら前後位置を補正、スタートなら停止を要求する
// 引数         distance_mm: 今周期の移動距離[mm]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void updateTraceMarker(float distance_mm)
{
	// クロスラインでは左右マーカーが同時に反応するため右マーカーとして扱わない。
	const bool right = (markerSensor == RIGHTMARKER) && countWhite() < COURSE_RETURN_CROSS_LINE_COUNT;
	const float step = fabsf(distance_mm);
	if (markerLatched)
	{
		markerGap_mm = right ? 0.0F : markerGap_mm + step;
		if (markerGap_mm >= COURSE_RETURN_MARKER_RELEASE_MM) markerLatched = false;
		return;
	}
	if (!right)
	{
		markerActive = false;
		return;
	}
	if (!markerActive)
	{
		markerActive = true;
		markerRun_mm = 0.0F;
		markerOnsetS_mm = poseS_mm;
	}
	markerRun_mm += step;
	if (markerRun_mm < COURSE_RETURN_MARKER_CONFIRM_MM) return;

	markerActive = false;
	markerLatched = true;
	markerGap_mm = 0.0F;
	if (!goalAnchored &&
		fabsf(markerOnsetS_mm + COURSE_RETURN_GOAL_TO_START_MM) <= COURSE_RETURN_GOAL_ANCHOR_TOL_MM)
	{
		// 原点はスタートマーカーの反応開始位置。ゴールマーカーの反応開始位置で前後誤差を消す。
		poseS_mm = -COURSE_RETURN_GOAL_TO_START_MM + (poseS_mm - markerOnsetS_mm);
		goalAnchored = true;
	}
	else if (markerOnsetS_mm >= COURSE_RETURN_START_JUDGE_S_MM)
	{
		startMarkerReached = true;
	}
	// それ以外は規定と異なる位置のゴールマーカー等として無視し、推定位置で止める。
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnIsEnabled
// 処理概要     自動帰還の現在設定を取得する
// 引数         なし
// 戻り値       true: 有効、false: 無効
/////////////////////////////////////////////////////////////////////
bool courseReturnIsEnabled(void)
{
	return courseReturnEnabled;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnSetEnabled
// 処理概要     初期化または発進前の設定画面で自動帰還の有効設定を反映する
// 引数         enabled: trueなら有効、falseなら無効
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void courseReturnSetEnabled(bool enabled)
{
	courseReturnEnabled = enabled;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnStartTracking
// 処理概要     自動帰還が有効ならスタートマーカー検出位置を原点として自己位置の積分を開始する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void courseReturnStartTracking(void)
{
	if (!courseReturnEnabled) return;

	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	poseS_mm = 0.0F;
	poseN_mm = 0.0F;
	poseHeading_deg = 0.0F;
	runSumN_mm2 = 0.0F;
	runTravel_mm = 0.0F;
	phase = COURSE_RETURN_IDLE;
	failReason = COURSE_RETURN_FAIL_NONE;
	tracking = true;
	__set_PRIMASK(primask);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnStopTracking
// 処理概要     自己位置の積分と帰還を終了する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void courseReturnStopTracking(void)
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	tracking = false;
	phase = COURSE_RETURN_IDLE;
	abortRequest = false;
	__set_PRIMASK(primask);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnUpdatePose1ms
// 処理概要     左右平均エンコーダとジャイロZから車軸位置と方位を1msごとに積分する
// 引数         pulse: 左右平均の1ms増分[pulse]、gyroZ_dps: 校正後の角速度[deg/s、CW正]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void courseReturnUpdatePose1ms(int16_t pulse, float gyroZ_dps)
{
	if (!tracking) return;
	if (!isfinite(gyroZ_dps)) gyroZ_dps = 0.0F; // 帰還中はIMU異常として別に中止する。
	const float distance_mm = (float)pulse / PULSE_MILLIMETER;
	const CourseReturnPhase current = phase;
	if (current == COURSE_RETURN_TRACE || current == COURSE_RETURN_HOLD)
	{
		// 帰還の追従区間は直線。方位ドリフトで前後距離を縮めないよう走行距離をそのまま加える。
		poseS_mm += distance_mm;
	}
	else
	{
		const float midHeading = (poseHeading_deg + gyroZ_dps * 0.0005F) * COURSE_RETURN_DEG_TO_RAD;
		poseS_mm += distance_mm * cosf(midHeading);
		poseN_mm += distance_mm * sinf(midHeading);
		if (current == COURSE_RETURN_IDLE)
		{
			// 周回コースの軌跡は内側へ偏るため、距離平均の横位置で進入側を決める。
			runSumN_mm2 += poseN_mm * fabsf(distance_mm);
			runTravel_mm += fabsf(distance_mm);
		}
	}
	poseHeading_deg += gyroZ_dps * 0.001F;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 gateLegRisk
// 処理概要     線分がゲート前後の範囲（脚の範囲）を、脚に近い横位置で通るか判定する
// 引数         s0/n0: 始点[mm]、s1/n1: 終点[mm]、gateS: ゲート面の前後位置[mm]
// 戻り値       true: 脚に近い位置を通る、false: 範囲を通らないか十分離れている
/////////////////////////////////////////////////////////////////////
static bool gateLegRisk(float s0, float n0, float s1, float n1, float gateS)
{
	if (s0 == s1) return false; // 前後に動かない移動は経路の終点だけで、進入点はゲートから離れている
	// 前後の推定誤差と脚の奥行きを含む範囲で、線分の横位置の最小値を求める。
	const float t0 = (gateS - COURSE_RETURN_GATE_BAND_MM - s0) / (s1 - s0);
	const float t1 = (gateS + COURSE_RETURN_GATE_BAND_MM - s0) / (s1 - s0);
	const float tMin = fmaxf(0.0F, fminf(t0, t1));
	const float tMax = fminf(1.0F, fmaxf(t0, t1));
	if (tMin > tMax) return false; // 範囲を通らない
	const float nA = n0 + (n1 - n0) * tMin;
	const float nB = n0 + (n1 - n0) * tMax;
	const float minAbsN = (nA * nB <= 0.0F) ? 0.0F : fminf(fabsf(nA), fabsf(nB));
	return minAbsN < COURSE_RETURN_GATE_CLEAR_N_MM;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 buildRoute
// 処理概要     停止位置から進入点までの移動経路を作る。直線がスタート・ゴールゲートの脚の範囲を通る場合は、
//              ゲート付近からいったん前後に離れ、ゲート面を横切るなら脚より外側の経由点を置く
// 引数         s/n: 停止位置[mm]、side: 進入側（+1/-1）、targetS/N: 進入点[mm]、route: 作成した経路
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static void buildRoute(float s, float n, int8_t side, float targetS, float targetN, CourseReturnRoute *route)
{
	const float gates[] = {0.0F, -COURSE_RETURN_GOAL_TO_START_MM}; // スタートライン、ゴールライン
	route->count = 0U;
	// 進入点は両ゲートの間にあるため、横切るゲートは多くても1つ。
	for (uint32_t i = 0U; i < sizeof(gates) / sizeof(gates[0]); i++)
	{
		if (!gateLegRisk(s, n, targetS, targetN, gates[i])) continue;
		// 停止位置の側。ゲート面上なら進入点の側とみなす。
		const float away = (s > gates[i] || (s == gates[i] && targetS > gates[i])) ? 1.0F : -1.0F;
		const float clearN = (float)side * COURSE_RETURN_GATE_CLEAR_N_MM;
		const float backS = gates[i] + away * COURSE_RETURN_GATE_DETOUR_S_MM;
		if (fabsf(s - gates[i]) < COURSE_RETURN_GATE_DETOUR_S_MM)
		{
			// ゲート面の近くに止まった場合は、横へ動く前にゲートから前後に離れる。
			route->s_mm[route->count] = backS;
			route->n_mm[route->count] = n;
			route->count++;
		}
		if ((s - gates[i]) * (targetS - gates[i]) < 0.0F)
		{
			// ゲート面を横切る場合は、脚より外側の横位置でゲートの手前と奥を通る。
			route->s_mm[route->count] = backS;
			route->n_mm[route->count] = clearN;
			route->count++;
			route->s_mm[route->count] = gates[i] - away * COURSE_RETURN_GATE_DETOUR_S_MM;
			route->n_mm[route->count] = clearN;
			route->count++;
		}
		break;
	}
	route->s_mm[route->count] = targetS;
	route->n_mm[route->count] = targetN;
	route->count++;

	// 各点から進入点までの残り経路長を求め、減速と移動距離上限に使う。
	route->restAfter_mm[route->count - 1U] = 0.0F;
	for (int32_t i = (int32_t)route->count - 2; i >= 0; i--)
	{
		route->restAfter_mm[i] = route->restAfter_mm[i + 1] +
			hypotf(route->s_mm[i + 1] - route->s_mm[i], route->n_mm[i + 1] - route->n_mm[i]);
	}
	route->length_mm = hypotf(route->s_mm[0] - s, route->n_mm[0] - n) + route->restAfter_mm[0];

	// 曲がり角がその場旋回の角度を超える経由点では、手前で減速して行き過ぎを抑える。
	for (uint32_t i = 0U; i < route->count; i++)
	{
		if (i + 1U >= route->count) { route->brakeAt[i] = true; break; }
		const float fromS = (i == 0U) ? s : route->s_mm[i - 1U];
		const float fromN = (i == 0U) ? n : route->n_mm[i - 1U];
		const float inDeg = atan2f(route->n_mm[i] - fromN, route->s_mm[i] - fromS) * COURSE_RETURN_RAD_TO_DEG;
		const float outDeg = atan2f(route->n_mm[i + 1U] - route->n_mm[i], route->s_mm[i + 1U] - route->s_mm[i]) *
			COURSE_RETURN_RAD_TO_DEG;
		route->brakeAt[i] = fabsf(wrapDeg(outDeg - inDeg)) > COURSE_RETURN_PIVOT_ANGLE_DEG;
	}
}
/////////////////////////////////////////////////////////////////////
// モジュール名 checkStart
// 処理概要     帰還を開始できるか判定し、進入側と移動経路を求める。状態は変更しない
// 引数         stopReason: 緊急停止要因（emergencyStop.hのSTOP_*）
//              side: 進入側（+1: 横位置正側、-1: 負側）、route: 停止位置から進入点までの移動経路
// 戻り値       COURSE_RETURN_START_OK: 開始可能、その他: 開始しない理由
/////////////////////////////////////////////////////////////////////
static CourseReturnStartResult checkStart(uint8_t stopReason, int8_t *side, CourseReturnRoute *route)
{
	if (!courseReturnEnabled) return COURSE_RETURN_START_DISABLED;

	// 完全逸脱は全モード、自己位置喪失（軌跡逸脱）はPATH系の2次走行だけで発生する。
	const bool courseOut = stopReason == STOP_LINESENSOR_UNBRIGHT;
	const bool pathLost = stopReason == STOP_LOCALIZATION && isPathRunMode(optimalTrace);
	if (!courseOut && !pathLost) return COURSE_RETURN_START_NOT_COURSE_OUT;
	if (!tracking) return COURSE_RETURN_START_NO_ORIGIN;
	// PATH系はジャイロの非有限値でも自己位置喪失になるため、IMU値も確認する。
	if (!initIMU || !BMI088val.Initialized || calibratIMU || !isfinite(imuVal.gyro.z))
		return COURSE_RETURN_START_IMU;
	if (!isLineSensorCalibrationValid()) return COURSE_RETURN_START_LINE_CALIB;

	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	const float s = poseS_mm, n = poseN_mm;
	const float meanN = (runTravel_mm > 0.0F) ? runSumN_mm2 / runTravel_mm : 0.0F;
	__set_PRIMASK(primask);
	if (!isfinite(s) || !isfinite(n)) return COURSE_RETURN_START_TOO_FAR;
	// コース外側は板の縁が近い場合があるため、軌跡から判定した内側から進入する。
	*side = (fabsf(meanN) >= COURSE_RETURN_INTERIOR_MIN_MM) ? ((meanN > 0.0F) ? 1 : -1) :
		((n >= 0.0F) ? 1 : -1);
	buildRoute(s, n, *side, COURSE_RETURN_CAPTURE_S_MM, (float)*side * COURSE_RETURN_APPROACH_OFFSET_MM, route);
	if (!isfinite(route->length_mm) || route->length_mm > COURSE_RETURN_MAX_START_DISTANCE_MM)
		return COURSE_RETURN_START_TOO_FAR;
	return COURSE_RETURN_START_OK;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnCanBegin
// 処理概要     停止後に帰還を開始する予定か判定する。ログ保存前にBLE送信の要否を決めるために使う
// 引数         stopReason: 緊急停止要因（emergencyStop.hのSTOP_*）
// 戻り値       COURSE_RETURN_START_OK: 開始可能、その他: 開始しない理由
/////////////////////////////////////////////////////////////////////
CourseReturnStartResult courseReturnCanBegin(uint8_t stopReason)
{
	int8_t side;
	CourseReturnRoute route;
	return checkStart(stopReason, &side, &route);
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnBegin
// 処理概要     コースアウトまたはPATH系の軌跡逸脱で停止した後、帰還を開始できるか判定し、開始する
// 引数         stopReason: 緊急停止要因（emergencyStop.hのSTOP_*）
// 戻り値       COURSE_RETURN_START_OK: 開始、その他: 開始しない理由
/////////////////////////////////////////////////////////////////////
CourseReturnStartResult courseReturnBegin(uint8_t stopReason)
{
	int8_t side;
	CourseReturnRoute route;
	const CourseReturnStartResult result = checkStart(stopReason, &side, &route);
	if (result != COURSE_RETURN_START_OK) return result;

	const uint32_t primask = __get_PRIMASK();
	powerLineSensors(1); // マーカーセンサーもラインセンサーの位相で点灯する。
	__disable_irq();
	approachSide = side;
	navRoute = route;
	navIndex = 0U;
	faceHeading_deg = (side > 0) ? -90.0F : 90.0F; // 白線へ向かう方向。CW正なので右側からは-90deg。
	navTravel_mm = 0.0F;
	navLimit_mm = route.length_mm * 1.5F + COURSE_RETURN_NAV_EXTRA_MM;
	elapsedMs = 0U;
	stallMs = 0U;
	sweepStep = 0U;
	goalAnchored = false;
	markerActive = false;
	markerLatched = false;
	stopHolding = false;
	stopHoldMs = 0U;
	startMarkerReached = false;
	abortRequest = false;
	failReason = COURSE_RETURN_FAIL_NONE;
	speedCommand_mps = 0.0F;
	yawTarget_dps = 0.0F;
	yawBoost = 0.0F;
	speedBoost = 0.0F;
	setTargetSpeed(0.0F);
	setTargetAngularVelocity(0.0F);
	veloCtrl.Int = 0.0F;
	yawRateCtrl.Int = 0.0F;
	lineTraceCtrl.Int = 0.0F;
	setPhase(COURSE_RETURN_NAV);
	__set_PRIMASK(primask);
	return COURSE_RETURN_START_OK;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnControl1ms
// 処理概要     帰還中の監視と段階別のモーター出力を1msごとに行う。
//              速度PIDとラインPIDは同じ割り込みで先に更新しておく
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void courseReturnControl1ms(void)
{
	const CourseReturnPhase current = phase;
	if (current == COURSE_RETURN_IDLE || current == COURSE_RETURN_DONE || current == COURSE_RETURN_FAILED) return;

	elapsedMs++;
	phaseMs++;
	const float distance_mm = (float)encCurrentN / PULSE_MILLIMETER;
	phaseTravel_mm += fabsf(distance_mm);

	if (abortRequest) { failReturn(COURSE_RETURN_FAIL_CANCEL); return; }
	if (!initIMU || !BMI088val.Initialized || !isfinite(imuVal.gyro.z))
	{
		failReturn(COURSE_RETURN_FAIL_IMU);
		return;
	}
	if (elapsedMs >= COURSE_RETURN_TIMEOUT_MS) { failReturn(COURSE_RETURN_FAIL_TIMEOUT); return; }

	// 前回の指令に対する動きから静止摩擦補正を更新する。
	updateBoost();
	// 補正出力を上限まで上げても左右とも回らない状態が続けば、衝突・乗り上げとみなす。
	const bool boostSaturated = yawBoost >= COURSE_RETURN_YAW_BOOST_MAX ||
		speedBoost >= COURSE_RETURN_SPEED_BOOST_MAX;
	const int32_t wheelPulse = abs(encCurrentL) + abs(encCurrentR);
	if (boostSaturated && wheelPulse < COURSE_RETURN_STALL_PULSE)
	{
		if (++stallMs >= COURSE_RETURN_STALL_MS) { failReturn(COURSE_RETURN_FAIL_STUCK); return; }
	}
	else
	{
		stallMs = 0U;
	}

	const float heading = poseHeading_deg;
	switch (current)
	{
	case COURSE_RETURN_NAV:
	{
		navTravel_mm += fabsf(distance_mm);
		if (navTravel_mm > navLimit_mm) { failReturn(COURSE_RETURN_FAIL_NAV_DISTANCE); return; }
		float remaining, error;
		for (;;)
		{
			const float ds = navRoute.s_mm[navIndex] - poseS_mm;
			const float dn = navRoute.n_mm[navIndex] - poseN_mm;
			remaining = hypotf(ds, dn);
			error = wrapDeg(atan2f(dn, ds) * COURSE_RETURN_RAD_TO_DEG - heading);
			// ゲートを避ける経由点は止まらずに通過し、同じ周期で次の点へ向かう。
			if (navIndex + 1U < navRoute.count &&
				(remaining <= COURSE_RETURN_WAYPOINT_PASS_MM ||
				(remaining <= 2.0F * COURSE_RETURN_WAYPOINT_PASS_MM && fabsf(error) > 90.0F)))
			{
				navIndex++;
				continue;
			}
			break;
		}
		// 到着、または到着直前で進入点を通り過ぎたら垂直旋回へ移る。
		if (navIndex + 1U >= navRoute.count && (remaining <= COURSE_RETURN_ARRIVE_MM ||
			(remaining <= 4.0F * COURSE_RETURN_ARRIVE_MM && fabsf(error) > 90.0F)))
		{
			setPhase(COURSE_RETURN_FACE_LINE);
			outputYaw(0.0F, headingRate(wrapDeg(faceHeading_deg - heading), COURSE_RETURN_YAW_RATE_MAX_DPS));
			return;
		}
		// 減速は、曲がり角の大きい経由点と進入点までの残り経路長で決める。
		const float brakeRemaining = navRoute.brakeAt[navIndex] ? remaining : remaining + navRoute.restAfter_mm[navIndex];
		float speed = brakeSpeed(COURSE_RETURN_NAV_SPEED_MPS, brakeRemaining);
		speed = (fabsf(error) > COURSE_RETURN_PIVOT_ANGLE_DEG) ? 0.0F :
			speed * cosf(error * COURSE_RETURN_DEG_TO_RAD);
		outputYaw(speed, headingRate(error, COURSE_RETURN_YAW_RATE_MAX_DPS));
		return;
	}
	case COURSE_RETURN_FACE_LINE:
	{
		const float error = wrapDeg(faceHeading_deg - heading);
		outputYaw(0.0F, pivotRate(error, COURSE_RETURN_YAW_RATE_MAX_DPS, COURSE_RETURN_HEADING_TOL_DEG));
		if (fabsf(error) <= COURSE_RETURN_HEADING_TOL_DEG && fabsf(imuVal.gyro.z) <= COURSE_RETURN_SETTLE_RATE_DPS &&
			speedCommand_mps == 0.0F)
			settleMs++;
		else
			settleMs = 0U;
		if (settleMs >= COURSE_RETURN_SETTLE_MS)
		{
			seekMask = 0U;
			seekDark_mm = 0.0F;
			setPhase(COURSE_RETURN_SEEK);
		}
		return;
	}
	case COURSE_RETURN_SEEK:
	{
		const float error = wrapDeg(faceHeading_deg - heading);
		const float sensorN = poseN_mm + COURSE_RETURN_SENSOR_FORWARD_MM * sinf(heading * COURSE_RETURN_DEG_TO_RAD);
		// 垂直進入ではセンサー列が白帯と平行になる。白線は列の全幅（両端±41.7mm）にかかるが、
		// 長さ80mmのマーカーは両端素子に同時にはかからないため、両端素子とも白を見た白帯だけを白線とする。
		// 中央素子が先に、両端素子（前方76mm）が約19mm後に白帯へ入るので、ひと続きの白帯の中で記録する。
		const uint16_t mask = whiteMask();
		if (mask != 0U && fabsf(sensorN) <= COURSE_RETURN_CAPTURE_GATE_MM)
		{
			seekMask |= mask;
			seekDark_mm = 0.0F;
		}
		else if (seekMask != 0U)
		{
			seekDark_mm += fabsf(distance_mm);
			if (seekDark_mm >= COURSE_RETURN_SEEK_STRIPE_GAP_MM) seekMask = 0U; // マーカー等を通過した
		}
		const uint16_t endMask = (uint16_t)((1U << 0) | (1U << (NUM_SENSORS - 1U)));
		if ((seekMask & endMask) == endMask)
		{
			// 端素子が白線に入った位置から、車軸と白線中央の距離を円弧の半径とみなし、推定横位置の誤差を消す。
			poseN_mm = -COURSE_RETURN_ARC_RADIUS_MM * sinf(heading * COURSE_RETURN_DEG_TO_RAD);
			setPhase(COURSE_RETURN_ARC);
		}
		else if ((float)approachSide * sensorN < -COURSE_RETURN_SEEK_OVERSHOOT_MM)
		{
			failReturn(COURSE_RETURN_FAIL_NO_LINE);
			return;
		}
		outputYaw(COURSE_RETURN_SEEK_SPEED_MPS, headingRate(error, COURSE_RETURN_YAW_RATE_MAX_DPS));
		return;
	}
	case COURSE_RETURN_ARC:
	{
		// 車軸から白線中央までの距離を半径とする円弧で、スタート方向（方位0deg）へ曲がる。
		// 円弧の終点で車軸が白線上、センサーが前方の白線上に来る。車軸を白線上へ進めてからその場旋回すると
		// センサーが白線の外側95mmを掃き、コース板の縁や床を白線と誤認するため。
		const float turnSign = (faceHeading_deg < 0.0F) ? 1.0F : -1.0F;
		const float arcLength_mm = COURSE_RETURN_ARC_RADIUS_MM * 0.5F * 3.14159265F;
		float target = faceHeading_deg + turnSign * (phaseTravel_mm / COURSE_RETURN_ARC_RADIUS_MM) * COURSE_RETURN_RAD_TO_DEG;
		target = (turnSign > 0.0F) ? fminf(target, 0.0F) : fmaxf(target, 0.0F);
		const float error0 = wrapDeg(-heading);
		// 白線と平行に近い終盤だけ捕捉する。垂直に近い向きでは円弧状のセンサー列の中央だけが縁を越え、白線と同じ形に見える。
		if (fabsf(error0) <= COURSE_RETURN_ARC_CAPTURE_DEG && lineShapeOk()) { enterTrace(); return; }
		const float speed = brakeSpeed(COURSE_RETURN_ARC_SPEED_MPS, arcLength_mm - phaseTravel_mm);
		const float feedForward = (phaseTravel_mm < arcLength_mm) ?
			turnSign * (speedCommand_mps * 1000.0F / COURSE_RETURN_ARC_RADIUS_MM) * COURSE_RETURN_RAD_TO_DEG : 0.0F;
		outputYaw(speed, feedForward + headingRate(wrapDeg(target - heading), COURSE_RETURN_YAW_RATE_MAX_DPS));
		// 終点では方位補正の微小な往復で左右平均パルスが0にそろわないため、エンコーダでなく旋回の収まりで判定する。
		if (speed == 0.0F && speedCommand_mps == 0.0F && fabsf(imuVal.gyro.z) <= COURSE_RETURN_SETTLE_RATE_DPS) settleMs++;
		else settleMs = 0U;
		if (settleMs >= COURSE_RETURN_SETTLE_MS)
		{
			// 円弧の終点で見つからなければ、その場で左右を探す。
			sweepStep = 0U;
			setPhase(COURSE_RETURN_SWEEP);
		}
		return;
	}
	case COURSE_RETURN_SWEEP:
	{
		const float error0 = wrapDeg(-heading);
		if (fabsf(error0) <= COURSE_RETURN_SWEEP_WINDOW_DEG && lineShapeOk()) { enterTrace(); return; }
		// 右→左→中央の順に探し、見つからなければ中止する。
		const float target = (sweepStep == 0U) ? COURSE_RETURN_SWEEP_DEG :
			((sweepStep == 1U) ? -COURSE_RETURN_SWEEP_DEG : 0.0F);
		const float error = wrapDeg(target - heading);
		if (fabsf(error) <= COURSE_RETURN_SWEEP_STEP_TOL_DEG)
		{
			if (++sweepStep > 2U) { failReturn(COURSE_RETURN_FAIL_NO_LINE); return; }
		}
		outputYaw(0.0F, copysignf(COURSE_RETURN_SWEEP_RATE_DPS, error));
		return;
	}
	case COURSE_RETURN_TRACE:
	{
		updateTraceMarker(distance_mm);
		if (allDark())
		{
			if (++lineLostMs >= COURSE_RETURN_LINE_LOST_MS) { failReturn(COURSE_RETURN_FAIL_LINE_LOST); return; }
		}
		else
		{
			lineLostMs = 0U;
		}
		// 床は全素子が明るく暗部判定では止まらないため、白素子の多い状態と方位の外れで白線外を検出する。
		if (countWhite() >= COURSE_RETURN_CROSS_LINE_COUNT)
		{
			wideWhite_mm += fabsf(distance_mm);
			wideWhiteMs++;
			if (wideWhite_mm >= COURSE_RETURN_WIDE_WHITE_MM || wideWhiteMs >= COURSE_RETURN_WIDE_WHITE_MS)
			{
				failReturn(COURSE_RETURN_FAIL_OFF_LINE);
				return;
			}
		}
		else
		{
			wideWhite_mm = 0.0F;
			wideWhiteMs = 0U;
		}
		if (fabsf(wrapDeg(heading)) > COURSE_RETURN_TRACE_HEADING_MAX_DEG) { failReturn(COURSE_RETURN_FAIL_OFF_LINE); return; }
		float speed = 0.0F;
		if (phaseMs > COURSE_RETURN_TRACE_SETTLE_MS)
		{
			const float remaining = -COURSE_RETURN_STOP_BEFORE_START_MM - poseS_mm;
			speed = brakeSpeed(COURSE_RETURN_TRACE_SPEED_MPS, remaining);
			if (startMarkerReached)
			{
				// 停止前にスタートマーカーへ達した。止まる前にマーカーを越えるため次走の原点にできない。
				failReturn(COURSE_RETURN_FAIL_START_PASSED);
				return;
			}
			if (speed == 0.0F)
			{
				speed = 0.0F;
				stopHolding = false;
				setPhase(COURSE_RETURN_HOLD);
			}
		}
		outputTrace(speed);
		return;
	}
	case COURSE_RETURN_HOLD:
	{
		if (!stopHolding && speedCommand_mps == 0.0F && encCurrentN == 0)
		{
			stopHolding = true;
			stopHoldMs = 0U;
		}
		if (!stopHolding)
		{
			outputTrace(0.0F); // 減速中は白線と平行を保つ。
			return;
		}
		// 速度0検出後は走行停止と同じく操舵を加えず、速度0のPID出力を保持する。
		rampSpeed(0.0F);
		yawTarget_dps = 0.0F;
		motorCommandOutSynth(0, veloCtrl.pwm, 0);
		if (++stopHoldMs >= COURSE_RETURN_STOP_HOLD_MS)
		{
			motorCommandOut(0, 0);
			phase = COURSE_RETURN_DONE;
		}
		return;
	}
	default:
		failReturn(COURSE_RETURN_FAIL_CANCEL);
		return;
	}
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnRequestAbort
// 処理概要     帰還の中止を要求する。次の1ms処理で停止する
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void courseReturnRequestAbort(void)
{
	abortRequest = true;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnIsActive
// 処理概要     帰還のモーター出力中か判定する
// 引数         なし
// 戻り値       true: 帰還中、false: 未開始・完了・中止
/////////////////////////////////////////////////////////////////////
bool courseReturnIsActive(void)
{
	const CourseReturnPhase current = phase;
	return current != COURSE_RETURN_IDLE && current != COURSE_RETURN_DONE && current != COURSE_RETURN_FAILED;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnGetPhase
// 処理概要     帰還の段階を取得する
// 引数         なし
// 戻り値       現在の段階
/////////////////////////////////////////////////////////////////////
CourseReturnPhase courseReturnGetPhase(void)
{
	return phase;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnGetFail
// 処理概要     帰還の中止理由を取得する
// 引数         なし
// 戻り値       中止理由。中止していなければCOURSE_RETURN_FAIL_NONE
/////////////////////////////////////////////////////////////////////
CourseReturnFail courseReturnGetFail(void)
{
	return failReason;
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnPhaseName
// 処理概要     帰還の段階の表示名を取得する
// 引数         value: 段階
// 戻り値       表示名
/////////////////////////////////////////////////////////////////////
const char *courseReturnPhaseName(CourseReturnPhase value)
{
	switch (value)
	{
	case COURSE_RETURN_NAV: return "Nav";
	case COURSE_RETURN_FACE_LINE: return "Face";
	case COURSE_RETURN_SEEK: return "Seek";
	case COURSE_RETURN_ARC: return "Arc";
	case COURSE_RETURN_SWEEP: return "Sweep";
	case COURSE_RETURN_TRACE: return "Trace";
	case COURSE_RETURN_HOLD: return "Stop";
	case COURSE_RETURN_DONE: return "Done";
	case COURSE_RETURN_FAILED: return "NG";
	default: return "Idle";
	}
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnFailName
// 処理概要     帰還の中止理由の表示名を取得する
// 引数         fail: 中止理由
// 戻り値       表示名
/////////////////////////////////////////////////////////////////////
const char *courseReturnFailName(CourseReturnFail fail)
{
	switch (fail)
	{
	case COURSE_RETURN_FAIL_CANCEL: return "Cancel";
	case COURSE_RETURN_FAIL_TIMEOUT: return "Timeout";
	case COURSE_RETURN_FAIL_STUCK: return "Stuck";
	case COURSE_RETURN_FAIL_NAV_DISTANCE: return "Nav far";
	case COURSE_RETURN_FAIL_NO_LINE: return "No line";
	case COURSE_RETURN_FAIL_LINE_LOST: return "Line lost";
	case COURSE_RETURN_FAIL_IMU: return "IMU";
	case COURSE_RETURN_FAIL_START_PASSED: return "Start pass";
	case COURSE_RETURN_FAIL_OFF_LINE: return "Off line";
	default: return "";
	}
}
/////////////////////////////////////////////////////////////////////
// モジュール名 courseReturnStartResultName
// 処理概要     帰還を開始しなかった理由の表示名を取得する
// 引数         result: 開始判定結果
// 戻り値       表示名
/////////////////////////////////////////////////////////////////////
const char *courseReturnStartResultName(CourseReturnStartResult result)
{
	switch (result)
	{
	case COURSE_RETURN_START_OK: return "OK";
	case COURSE_RETURN_START_DISABLED: return "Off";
	case COURSE_RETURN_START_NOT_COURSE_OUT: return "Not out";
	case COURSE_RETURN_START_NO_ORIGIN: return "No origin";
	case COURSE_RETURN_START_IMU: return "IMU";
	case COURSE_RETURN_START_LINE_CALIB: return "LS calib";
	case COURSE_RETURN_START_TOO_FAR: return "Too far";
	default: return "";
	}
}
