//====================================//
// インクルード
//====================================//
#include "pathSlip.h"
#include <math.h>
#include <stddef.h>

//====================================//
// グローバル変数の宣言、定義
//====================================//

//====================================//
// プロトタイプ宣言
//====================================//

/////////////////////////////////////////////////////////////////////
// モジュール名 pathSlipReset
// 処理概要     走行開始時または一次ログの先頭で滑りの状態を初期化する
// 引数         state: 滑りの状態
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void pathSlipReset(PathSlipState *state)
{
    *state = (PathSlipState){0};
}

/////////////////////////////////////////////////////////////////////
// モジュール名 pathSlipStep
// 処理概要     車輪の移動量と機体の旋回量から、滑りを含む対地移動量を求める
// 引数         state: 滑りの状態, wheelMm: 車輪の移動量[mm], yawRad: 旋回量[rad]（右旋回が正）
//              periodMs: 周期[ms], forwardMm/rightMm: 機体の前方・右方向の移動量[mm]
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void pathSlipStep(PathSlipState *state, float wheelMm, float yawRad, float periodMs,
    float *forwardMm, float *rightMm)
{
    *forwardMm = wheelMm;
    *rightMm = 0.0f;
    if (!isfinite(wheelMm) || !isfinite(yawRad) || !isfinite(periodMs) || periodMs <= 0.0f)
    {
        pathSlipReset(state);
        return;
    }
    float wheelMps = wheelMm / periodMs;
    float previousMps = state->started ? state->speedMps : wheelMps;
    state->speedMps = previousMps + (wheelMps - previousMps) * periodMs / (PATH_SLIP_SPEED_FILTER_MS + periodMs);
    state->started = true;
    // 加速度×移動量の合計は速度の2乗の差で決まる。微分によるノイズを累積させない。
    *forwardMm = wheelMm - 500.0f * PATH_SLIP_LONGITUDINAL_S2PM *
        (state->speedMps * state->speedMps - previousMps * previousMps);

    float speed = state->speedMps;
    if (PATH_SLIP_LATERAL_S2PM <= 0.0f || speed < PATH_SLIP_MIN_SPEED_MPS)
    {
        state->sideMps = 0.0f;
        return;
    }
    // 横滑りしながら旋回すると、横力に逆らって進む駆動力が「横滑り速度×旋回速度」の加速度分だけ増え、車輪が余分に回る。
    *forwardMm += 1000.0f * PATH_SLIP_LONGITUDINAL_S2PM * state->sideMps * yawRad * speed;

    // 旋回で生じる横速度をタイヤの横力が打ち消す。横力は滑り角に対しtanhで頭打ちになる。
    float side = state->sideMps - speed * yawRad;
    float load = fabsf(side) / (PATH_SLIP_LATERAL_S2PM * PATH_SLIP_LATERAL_LIMIT_MPS2 * speed);
    float softening = load > 0.001f ? tanhf(load) / load : 1.0f;
    // 後退差分で解き、低速の短い時定数でも発散させない。
    side /= 1.0f + softening * periodMs * 0.001f / (PATH_SLIP_LATERAL_S2PM * speed);
    float limit = PATH_SLIP_ANGLE_MAX_RAD * speed;
    state->sideMps = fminf(limit, fmaxf(-limit, side));
    *rightMm = state->sideMps * periodMs;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 pathSlipCurveAngleRad
// 処理概要     経路どおりに曲がるために必要な、進行方向に対する機体の向きを求める
// 引数         speedMps: 速度[m/s], curvatureRadPerMm: 経路の曲率[rad/mm]（右旋回が正）
// 戻り値       進行方向から見た機体の向き[rad]。右旋回では右が正
/////////////////////////////////////////////////////////////////////
float pathSlipCurveAngleRad(float speedMps, float curvatureRadPerMm)
{
    float ratio = speedMps * speedMps * curvatureRadPerMm * 1000.0f / PATH_SLIP_LATERAL_LIMIT_MPS2;
    if (!isfinite(ratio)) return 0.0f;
    // 上限付近のatanhの発散を避ける。0.95を超える横加速度は角度の上限で扱う。
    ratio = fminf(0.95f, fmaxf(-0.95f, ratio));
    float angle = PATH_SLIP_LATERAL_S2PM * PATH_SLIP_LATERAL_LIMIT_MPS2 * atanhf(ratio);
    return fminf(PATH_SLIP_ANGLE_MAX_RAD, fmaxf(-PATH_SLIP_ANGLE_MAX_RAD, angle));
}
