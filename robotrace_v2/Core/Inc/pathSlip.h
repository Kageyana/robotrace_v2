#ifndef PATH_SLIP_H_
#define PATH_SLIP_H_
//====================================//
// インクルード
//====================================//
#include <stdbool.h>

//====================================//
// 調整パラメータ
//====================================//
// 動画で測ったタイヤの滑り。一次の経路・地図と走行中の自己位置に同じ値を使う。
// 値は走行14442～14450の動画による（analysis/script/slip_form_from_video_20261224.py）。
#define PATH_SLIP_LATERAL_S2PM 0.0078f // 小さい横加速度での1m/s²あたりの横滑り角[rad/(m/s²)]。0で横滑りなし。
#define PATH_SLIP_LATERAL_LIMIT_MPS2 25.0f // タイヤの横力が頭打ちになる横加速度[m/s²]。近づくほど滑り角が急に増える。
#define PATH_SLIP_LONGITUDINAL_S2PM 0.009f // 前後加速度1m/s²あたりの、車輪の移動量に対する滑り[1/(m/s²)]。横滑り中の旋回に要る駆動力にも使う。0で前後滑りなし。
#define PATH_SLIP_SPEED_FILTER_MS 5.0f // 前後滑りに使う車輪速度の一次遅れ時定数[ms]。
#define PATH_SLIP_ANGLE_MAX_RAD 0.35f // 横滑り角の上限[rad]（約20deg）。
#define PATH_SLIP_HEADING_MAX_RAD 0.20f // 機体の向きの目標へ加える横滑り角の上限[rad]。大きすぎると限界付近で回り込みすぎる。
#define PATH_SLIP_MIN_SPEED_MPS 0.1f // 横滑りを計算する最低速度[m/s]。

//====================================//
// シンボル定義
//====================================//
#define PATH_SLIP_MODEL_VERSION 2U // 2: 横滑り中の旋回による前後の滑りを追加

typedef struct
{
    float sideMps; // 機体右方向の横滑り速度[m/s]
    float speedMps; // 平滑化した車輪速度[m/s]
    bool started; // 最初の速度を取得済み
} PathSlipState;

//====================================//
// プロトタイプ宣言
//====================================//
void pathSlipReset(PathSlipState *state);
void pathSlipStep(PathSlipState *state, float wheelMm, float yawRad, float periodMs,
    float *forwardMm, float *rightMm);
float pathSlipCurveAngleRad(float speedMps, float curvatureRadPerMm);

#endif
