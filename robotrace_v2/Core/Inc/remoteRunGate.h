#ifndef REMOTE_RUN_GATE_H_
#define REMOTE_RUN_GATE_H_
//====================================//
// インクルード
//====================================//
#include <stdbool.h>
#include <stdint.h>

//====================================//
// 調整パラメータ
//====================================//
#define REMOTE_RUN_WINDOW_MS 180000U // 電源ON（または前走の正常終了）から次の開始を受け付ける時間[ms]。
#define REMOTE_RUN_NOTICE_MS 5000U // 発進予告の表示時間[ms]。車輪が動くと最初から数え直す。
#define REMOTE_RUN_LINK_IDLE_MS 3000U // 停止中にPCの生存信号が途切れたとみなす時間[ms]。
#define REMOTE_RUN_LINK_MOTION_MS 1000U // 校正旋回・カウントダウン・走行中に途切れたとみなす時間[ms]。超えると停止する。
#define REMOTE_RUN_SWITCH_MS 30U // 機体スイッチの操作とみなす連続入力時間[ms]。
#define REMOTE_RUN_MAX_RUNS 10U // 1回の電源投入で開始できる最大走行数[回]。

typedef enum
{
	REMOTE_RUN_PHASE_CLOSED = 0, // PCとの手放し運転なし
	REMOTE_RUN_PHASE_OPEN,       // 設定・計画の受付中（停止）
	REMOTE_RUN_PHASE_NOTICE,     // 発進予告中（停止）
	REMOTE_RUN_PHASE_STARTED     // 校正旋回から走行後のログ送信まで
} RemoteRunPhase;

typedef struct
{
	uint32_t token;       // 1走ごとのPC識別子。0は無効
	uint32_t windowStart; // 受付時間の起点[ms]
	uint32_t beat;        // 最後に受け取った生存信号
	uint32_t beatAt;      // その受信時刻[ms]
	uint32_t maxGapMs;    // この走行で観測した生存信号の最大間隔[ms]
	uint32_t noticeAt;    // 予告の起点[ms]
	uint32_t pressedAt;   // スイッチ入力の開始時刻[ms]
	int32_t wheelL, wheelR; // 予告の起点での左右積算パルス
	uint8_t phase;
	uint8_t runs;         // この電源投入で開始した走行数
	bool pressing;        // スイッチ入力中
	bool pressed;         // 確定したスイッチ入力中
	bool blocked;         // trueなら次の電源投入まで受け付けない
} RemoteRunGate;

//====================================//
// グローバル変数の宣言、定義
//====================================//

//====================================//
// プロトタイプ宣言
//====================================//

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteGateSample
// 処理概要     生存信号とスイッチ入力を取り込む。スイッチ操作は次の電源投入まで受付を止める
// 引数         beat: PCが増やす値、switchOn: スイッチ入力中か、now: 現在時刻[ms]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
static inline void remoteGateSample(RemoteRunGate *g, uint32_t beat, bool switchOn, uint32_t now)
{
	if (beat != g->beat)
	{
		if (g->phase != REMOTE_RUN_PHASE_CLOSED && (uint32_t)(now - g->beatAt) > g->maxGapMs)
			g->maxGapMs = now - g->beatAt;
		g->beat = beat;
		g->beatAt = now;
	}
	if (!switchOn)
	{
		g->pressing = g->pressed = false;
		return;
	}
	if (!g->pressing) g->pressedAt = now;
	g->pressing = true;
	if ((uint32_t)(now - g->pressedAt) >= REMOTE_RUN_SWITCH_MS) g->pressed = g->blocked = true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteGateLinkLost
// 処理概要     生存信号が指定時間以上途切れたか判定する
// 引数         limitMs: 許容する間隔[ms]、now: 現在時刻[ms]
// 戻り値       true: 途切れた
/////////////////////////////////////////////////////////////////////
static inline bool remoteGateLinkLost(const RemoteRunGate *g, uint32_t limitMs, uint32_t now)
{
	return (uint32_t)(now - g->beatAt) >= limitMs;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteGateWindowLeft
// 処理概要     受付時間の残りを求める
// 引数         now: 現在時刻[ms]
// 戻り値       残り時間[ms]。0は受付終了
/////////////////////////////////////////////////////////////////////
static inline uint32_t remoteGateWindowLeft(const RemoteRunGate *g, uint32_t now)
{
	const uint32_t age = now - g->windowStart;
	return (g->blocked || g->runs >= REMOTE_RUN_MAX_RUNS || age >= REMOTE_RUN_WINDOW_MS) ?
		0U : REMOTE_RUN_WINDOW_MS - age;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteGateOpen
// 処理概要     1走分の手放し運転を受け付ける。前走と同じ識別子は拒否する
// 引数         token: 新しい識別子、eligible: 機体が開始条件を満たすか、now: 現在時刻[ms]
// 戻り値       true: 受付
/////////////////////////////////////////////////////////////////////
static inline bool remoteGateOpen(RemoteRunGate *g, uint32_t token, bool eligible, uint32_t now)
{
	if (g->phase != REMOTE_RUN_PHASE_CLOSED || token == 0U || token == g->token || !eligible ||
		remoteGateLinkLost(g, REMOTE_RUN_LINK_IDLE_MS, now) || remoteGateWindowLeft(g, now) == 0U) return false;
	g->token = token;
	g->maxGapMs = 0U;
	g->phase = REMOTE_RUN_PHASE_OPEN;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteGateNoticeBegin
// 処理概要     発進予告を開始する
// 引数         wheelL,wheelR: 左右積算パルス、now: 現在時刻[ms]
// 戻り値       true: 開始、false: 受付時間切れまたは順序違い
/////////////////////////////////////////////////////////////////////
static inline bool remoteGateNoticeBegin(RemoteRunGate *g, int32_t wheelL, int32_t wheelR, uint32_t now)
{
	if (g->phase != REMOTE_RUN_PHASE_OPEN || remoteGateWindowLeft(g, now) == 0U) return false;
	g->phase = REMOTE_RUN_PHASE_NOTICE;
	g->noticeAt = now;
	g->wheelL = wheelL;
	g->wheelR = wheelR;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 remoteGateNoticeLeft
// 処理概要     予告の残り時間を求める。車輪が動いた場合は、手で置き直し中とみなし最初から数える
// 引数         wheelL,wheelR: 左右積算パルス、tolerance: 静止とみなす幅[pulse]、now: 現在時刻[ms]
// 戻り値       残り時間[ms]。0は予告完了
/////////////////////////////////////////////////////////////////////
static inline uint32_t remoteGateNoticeLeft(RemoteRunGate *g, int32_t wheelL, int32_t wheelR,
	int32_t tolerance, uint32_t now)
{
	const int32_t left = wheelL - g->wheelL, right = wheelR - g->wheelR;
	if (left > tolerance || left < -tolerance || right > tolerance || right < -tolerance)
	{
		g->wheelL = wheelL;
		g->wheelR = wheelR;
		g->noticeAt = now;
	}
	const uint32_t age = now - g->noticeAt;
	return age >= REMOTE_RUN_NOTICE_MS ? 0U : REMOTE_RUN_NOTICE_MS - age;
}

#endif // REMOTE_RUN_GATE_H_
