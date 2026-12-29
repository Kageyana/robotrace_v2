#ifndef CONTROL_H_
#define CONTROL_H_
//====================================//
// インクルード
//====================================//
#include "speedParameters.h"
#include "SDcard.h"
#include "IMU.h"
#include <stdbool.h>
#include <stdint.h>
//====================================//
// 調整パラメータ
//====================================//
#define DISPLAY_INIT_DMA_TIMEOUT_MS 200U // 初期化・設定画面で表示DMAの完了を待つ上限[ms]。
#define ADC2_MODE_TIMEOUT_MS 10U // 切替後のDMA完了待ち上限[ms]。待機時はTIM3の1ms周期、連続取得時は電流の32点平均を更新する。
#define RUN_STOP_HOLD_MS 500U // 停止検出後、速度目標0のPID出力を継続する時間[ms]。メイン処理で経過を判定する。
#define AUTO_RUN_LOG_STATUS_DISPLAY_MS 1000U // 自動走行で次の解析画面に切り替わるまで、ログ保存・送信結果を表示する時間[ms]。
#define RUN_START_COUNTDOWN_MS 3000 // 走行前カウントダウンの時間[ms]。1ms周期で減算する。
#define RUN_START_CALIBRATION_DELAY_MS 2000 // カウント開始からIMU・電流校正開始までの待機時間[ms]。カウント終了後も校正正常完了まで停止する。
#define CONTROL_IRQ_PREEMPT_PRIORITY 3U // TIM6の運転時優先度。TIM3(1)/ADC DMA(2)の取得窓を優先し、起動時にCubeMX初期値0から切り替える。

// 速度パラメータの既定値。有効なSD設定値を優先する。
// 直線速度と横加速度はDISTANCE系・PATH群・PATH系最高速度群で同じ既定値を使う。
// PARAM_BOOST_1500～100は旧速度表の保存位置を保つための既定値で、速度計画には使わない。
#define PARAM_LATERAL_ACCEL 10.0F // 旋回の目標速度を決める横加速度（R300以上用・R100用）の既定値[m/s^2]。値↑で旋回速度が上がる。
#define LATERAL_ACCEL_MIN 1.0F // 横加速度の設定下限[m/s^2]。0では旋回で停止するため許可しない。
#define LATERAL_ACCEL_MAX 30.0F // 横加速度の設定上限[m/s^2]。
#define PARAM_SEARCH 1.0F // 一次走行の速度の既定値[m/s]。
#define PARAM_STOP 0.8F // ゴール後の停止動作に使う速度の既定値[m/s]。
#define PARAM_SHORTCUT 0.5F // 未使用（旧SHORTCUT速度上限）。targetSpeeds.txtの旧形式の保存位置を保つための既定値[m/s]。
#define PARAM_PATH_REPLAY 1.0F // 未使用（旧PATH速度上限）。targetSpeeds.txtの旧形式の保存位置を保つための既定値[m/s]。
#define PARAM_PATH_SPEED_SET 0.0F // PATH系4方式で使う速度群の既定値。0: PATH群、1: PATH系最高速度群。
#define PARAM_BOOST_STRAIGHT 2.8F // 直線区間の速度の既定値[m/s]。
#define PARAM_BOOST_1500 2.6F // 曲率半径1500mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_1300 2.4F // 曲率半径1300mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_1000 2.2F // 曲率半径1000mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_800 2.0F // 曲率半径800mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_700 1.8F // 曲率半径700mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_600 1.6F // 曲率半径600mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_500 1.5F // 曲率半径500mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_400 1.4F // 曲率半径400mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_300 1.3F // 曲率半径300mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_200 1.2F // 曲率半径200mmの区間の速度の既定値[m/s]。
#define PARAM_BOOST_100 1.1F // 曲率半径100mmの区間の速度の既定値[m/s]。
#define PARAM_DECEL_LEAD_MM 30.0F // DISTANCE/SLIPと全経路モード共通の減速先行距離の既定値[mm]。有効なSD値を優先し、0で無効。

#define PARAM_UP_STEP 1.02F // 速度パラメータ増加用の倍率[無次元]。現行コードでは未使用。

// ゴール
#define COUNT_GOAL 2 // 停止動作へ移るゴールマーカー検出回数[回]。

// クロスライン検出関連
#define TRACE_CROSSLINE_TH			2000 // クロスライン検出に使うラインセンサーの閾値[正規化AD値]。
#define TRACE_CROSSLINE_DISTANCE	60 // クロスライン付近でゲインを変更する距離[mm]。
#define TRACE_CROSSLINE_KP 1 // 1次走行のクロスライン通過中に使う比例ゲイン[1ms周期、ラインPIDと同じ倍率]。

// 走行中ゲイン変更関連
#define TRACE_STRAIGHT_KD 6 // DISTANCEの直線区間で使う微分ゲイン[1ms周期、ラインPIDと同じ倍率]。
#define GAIN_CHANGE_ROC_ENTER			500 // カーブ用ゲインへ切り替える計画曲率半径の閾値[mm]。
#define GAIN_CHANGE_ROC_EXIT			600 // 直線用ゲインへ戻す計画曲率半径の閾値[mm]。
#define GAIN_CHANGE_LOOKAHEAD_ENTER		4 // カーブ進入判定で先読みする速度計画の要素数[点]。
#define GAIN_CHANGE_LOOKAHEAD_EXIT		2 // 直線復帰判定で先読みする速度計画の要素数[点]。
#define GAIN_CHANGE_STRAIGHT_STABLE_MM	20 // 直線用ゲインへの復帰に必要な連続直線距離[mm]。

//====================================//
// シンボル定義
//====================================//
#define LINE_GAIN_POLICY_VERSION 2U // DISTANCE/SLIPの切替方式。2:計画ROCのみ、旧方式は実測ROCも使用。
#define PATTERN_GOAL_STOP 101U // ゴール後の減速・停止保持。1ms処理は保持前に角速度FBライン追従＋左右輪速度PID、保持用に平均速度PIDを更新する。

// スタートモード
#define START_SERACH 3
#define START_OPTIMAL 4

// ファイル名
#define FILENAME_TARGET_SPEED "targetSpeeds"


//====================================//
// グローバル変数の宣言、定義
//====================================//
// パターン、モード関連
extern uint8_t patternTrace;	// パターン番号
extern bool modeDSP;			// LCD表示選択
extern bool modeLOG;			// ログ取得状況
extern bool initMSD;			// microSD初期化状況
extern bool initLCD;			// LCD初期化状況
extern bool initIMU;			// IMU初期化状況
extern bool initCurrent;		// 電流センサ初期化状況
extern uint8_t autoStart;		// 5走を自動で開始する
extern bool stateCrossLine;		// クロスライン検出状態
extern float rocrun; 			// 曲率半径計算用変数

extern uint16_t analogValLSon[11]; // ADC結果格納配列
extern uint16_t analogValLSoff[11]; // ADC結果格納配列
extern uint16_t analogVal2[4];	// ADC結果格納配列

// パラメータ関連
extern speedParam tgtParam;

// マーカー関連
extern uint8_t courseMarker;
extern uint8_t beforeCourseMarker;
extern uint16_t cntMarker;
extern uint8_t courseMarkerLog;

// タイマ関連
extern uint32_t cntRun;
extern uint32_t goalTime;		// ゴールまたは停止までの走行時間[ms]
extern int16_t countdown;
//====================================//
// プロトタイプ宣言
//====================================//
void initSystem(void);
void loopSystem(void);
bool runEmergencyBraking(void);
void runMotorOutput1ms(void);
void runStateUpdate1ms(void);
bool setSetupIMUActive(bool active);
void setADC2Standby(bool standby);
void emergencyStop(void);
void countDown(void);
void changeGain(void);
void resetLineGainState(void);
void getADC2(void);
void setEncoderVal(void);
void writeTgtspeeds(void);
void readTgtspeeds(void);
void checkCrossLine(void);
void Control_ApplyMarkerCorrection_p(int32_t diff_p);
int32_t Control_GetEncCurrentCorr_p(void);

#endif // CONTROL_H_
