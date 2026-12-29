#ifndef SPEED_PARAMETERS_H_
#define SPEED_PARAMETERS_H_
//====================================//
// インクルード
//====================================//

//====================================//
// シンボル定義
//====================================//

// SD保存順・既定値・UI表示・調整幅・有効範囲・単位・ログ出力対象の共通定義。
// X(メンバー, 既定値, 表示名, 調整幅, 最小値, 最大値, 表示単位, メタデータ出力1/0)
// メタデータ出力1は設定値をそのまま出力する。曲率別速度と加減速度は、走行で使った群の値をSDcard.cで
// 旧形式と同じtgtParam.bst*・acceleF/acceleDのキーへ出力する（メタデータの4096B上限のため）。
// bst500の既定値はPARAM_BOOST_500を使用する。
// 旧形式の19項目。保存順を変えない。bst*はDISTANCE/SLIPの曲率別速度、acceleF/acceleDはPATH群の加減速度。
// shortCutとpathReplayは速度上限の廃止で未使用。旧形式ファイルの読込位置を保つため保存位置だけ残し、画面に表示しない。
// bst1500～bst100（pathBst*・maxBst*も同じ）は、旋回速度を横加速度から求める方式への変更で未使用。直線のbstStraightだけを使う。
#define SPEED_PARAM_LEGACY_FIELDS(X) \
    X(search, PARAM_SEARCH, "STRAIGHT", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(stop, PARAM_STOP, "STOP", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bstStraight, PARAM_BOOST_STRAIGHT, "DST STRT", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst1500, PARAM_BOOST_1500, "DST 1500", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst1300, PARAM_BOOST_1300, "DST 1300", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst1000, PARAM_BOOST_1000, "DST 1000", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst800, PARAM_BOOST_800, "DST 800", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst700, PARAM_BOOST_700, "DST 700", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst600, PARAM_BOOST_600, "DST 600", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst500, PARAM_BOOST_500, "DST 500", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst400, PARAM_BOOST_400, "DST 400", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst300, PARAM_BOOST_300, "DST 300", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst200, PARAM_BOOST_200, "DST 200", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(bst100, PARAM_BOOST_100, "DST 100", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(acceleF, MACHINEACCELE, "PTH acceleF", 0.1F, 0.0F, 20.0F, "m/ss", 0) \
    X(acceleD, MACHINEDECREACE, "PTH acceleD", 0.1F, 0.0F, 20.0F, "m/ss", 0) \
    X(shortCut, PARAM_SHORTCUT, "unused", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(decelLeadMm, PARAM_DECEL_LEAD_MM, "dLead", 1.0F, 0.0F, 99.0F, "mm", 1) \
    X(pathReplay, PARAM_PATH_REPLAY, "unused", 0.1F, 0.0F, 10.0F, "m/s", 0)

// 旧形式の後ろへ追加した29項目。
// pathBst*: PATH群の曲率別速度、distAccele*: DISTANCE/SLIPの加減速度、
// maxBst*・maxAccele*: PATH系最高速度群の曲率別速度と加減速度、
// pathSpeedSet: PATH系4方式で使う群（0: PATH群、1: PATH系最高速度群）。
#define SPEED_PARAM_GROUP_FIELDS(X) \
    X(pathBstStraight, PARAM_BOOST_STRAIGHT, "PTH STRT", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst1500, PARAM_BOOST_1500, "PTH 1500", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst1300, PARAM_BOOST_1300, "PTH 1300", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst1000, PARAM_BOOST_1000, "PTH 1000", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst800, PARAM_BOOST_800, "PTH 800", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst700, PARAM_BOOST_700, "PTH 700", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst600, PARAM_BOOST_600, "PTH 600", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst500, PARAM_BOOST_500, "PTH 500", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst400, PARAM_BOOST_400, "PTH 400", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst300, PARAM_BOOST_300, "PTH 300", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst200, PARAM_BOOST_200, "PTH 200", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(pathBst100, PARAM_BOOST_100, "PTH 100", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(distAcceleF, MACHINEACCELE, "DST acceleF", 0.1F, 0.0F, 20.0F, "m/ss", 0) \
    X(distAcceleD, MACHINEDECREACE, "DST acceleD", 0.1F, 0.0F, 20.0F, "m/ss", 0) \
    X(maxBstStraight, PARAM_BOOST_STRAIGHT, "MAX STRT", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst1500, PARAM_BOOST_1500, "MAX 1500", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst1300, PARAM_BOOST_1300, "MAX 1300", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst1000, PARAM_BOOST_1000, "MAX 1000", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst800, PARAM_BOOST_800, "MAX 800", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst700, PARAM_BOOST_700, "MAX 700", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst600, PARAM_BOOST_600, "MAX 600", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst500, PARAM_BOOST_500, "MAX 500", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst400, PARAM_BOOST_400, "MAX 400", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst300, PARAM_BOOST_300, "MAX 300", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst200, PARAM_BOOST_200, "MAX 200", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxBst100, PARAM_BOOST_100, "MAX 100", 0.1F, 0.0F, 10.0F, "m/s", 0) \
    X(maxAcceleF, MACHINEACCELE, "MAX acceleF", 0.1F, 0.0F, 20.0F, "m/ss", 0) \
    X(maxAcceleD, MACHINEDECREACE, "MAX acceleD", 0.1F, 0.0F, 20.0F, "m/ss", 0) \
    X(pathSpeedSet, PARAM_PATH_SPEED_SET, "PATH SET", 1.0F, 0.0F, 1.0F, "", 0)

// 48項目の後ろへ追加した3項目。旋回の目標速度をsqrt(横加速度×曲率半径)で求めるときの、R300以上の横加速度。
// 48項目以下のファイルでは旧速度表から換算せず、既定値で補う。
#define SPEED_PARAM_LATERAL_FIELDS(X) \
    X(distLatAccel, PARAM_LATERAL_ACCEL, "DST latAcc", 0.5F, LATERAL_ACCEL_MIN, LATERAL_ACCEL_MAX, "m/ss", 0) \
    X(pathLatAccel, PARAM_LATERAL_ACCEL, "PTH latAcc", 0.5F, LATERAL_ACCEL_MIN, LATERAL_ACCEL_MAX, "m/ss", 0) \
    X(maxLatAccel, PARAM_LATERAL_ACCEL, "MAX latAcc", 0.5F, LATERAL_ACCEL_MIN, LATERAL_ACCEL_MAX, "m/ss", 0)

// 51項目の後ろへ追加した3項目。小さい半径（R100）の横加速度。R300以上は上の3項目を使い、その間は速度の2乗を直線で補間する。
// 51項目のファイルでは同じ群の上の値を引き継ぐ（1つの横加速度だけで決めていたときと同じ速度になる）。
#define SPEED_PARAM_LATERAL_R100_FIELDS(X) \
    X(distLatAccelR100, PARAM_LATERAL_ACCEL, "DST lat R100", 0.5F, LATERAL_ACCEL_MIN, LATERAL_ACCEL_MAX, "m/ss", 0) \
    X(pathLatAccelR100, PARAM_LATERAL_ACCEL, "PTH lat R100", 0.5F, LATERAL_ACCEL_MIN, LATERAL_ACCEL_MAX, "m/ss", 0) \
    X(maxLatAccelR100, PARAM_LATERAL_ACCEL, "MAX lat R100", 0.5F, LATERAL_ACCEL_MIN, LATERAL_ACCEL_MAX, "m/ss", 0)

#define SPEED_PARAM_FIELDS(X) SPEED_PARAM_LEGACY_FIELDS(X) SPEED_PARAM_GROUP_FIELDS(X) SPEED_PARAM_LATERAL_FIELDS(X) \
    SPEED_PARAM_LATERAL_R100_FIELDS(X)

// 項目数の少ない旧ファイルを読むとき、追加項目を補う元の項目。X(追加項目, 元の項目)
// 旧形式ではPATH系とDISTANCEが同じ速度表、PATH系がacceleF/acceleDを使っていたため、その保存値を引き継ぐ。
// distAccele*は旧形式で定数だったため、pathSpeedSetは新規のため、既定値で補う。
#define SPEED_PARAM_INHERIT_FIELDS(X) \
    X(pathBstStraight, bstStraight) X(pathBst1500, bst1500) X(pathBst1300, bst1300) \
    X(pathBst1000, bst1000) X(pathBst800, bst800) X(pathBst700, bst700) \
    X(pathBst600, bst600) X(pathBst500, bst500) X(pathBst400, bst400) \
    X(pathBst300, bst300) X(pathBst200, bst200) X(pathBst100, bst100) \
    X(maxBstStraight, bstStraight) X(maxBst1500, bst1500) X(maxBst1300, bst1300) \
    X(maxBst1000, bst1000) X(maxBst800, bst800) X(maxBst700, bst700) \
    X(maxBst600, bst600) X(maxBst500, bst500) X(maxBst400, bst400) \
    X(maxBst300, bst300) X(maxBst200, bst200) X(maxBst100, bst100) \
    X(maxAcceleF, acceleF) X(maxAcceleD, acceleD) \
    X(distLatAccelR100, distLatAccel) X(pathLatAccelR100, pathLatAccel) X(maxLatAccelR100, maxLatAccel)

// 機体ディスプレイの速度設定画面で切り替える群と表示順。X(メンバー)
// 共通: 一次走行速度・ゴール後停止速度・減速先行距離・PATH系4方式で使う群
#define SPEED_PARAM_UI_COMMON(X) X(search) X(stop) X(decelLeadMm) X(pathSpeedSet)
// DISTANCE系: DISTANCE/SLIPの直線速度・横加速度・加減速度
#define SPEED_PARAM_UI_DISTANCE(X) \
    X(bstStraight) X(distLatAccel) X(distLatAccelR100) X(distAcceleF) X(distAcceleD)
// PATH群: pathSpeedSet=0のときPATH系4方式で使う直線速度・横加速度・加減速度
#define SPEED_PARAM_UI_PATH(X) \
    X(pathBstStraight) X(pathLatAccel) X(pathLatAccelR100) X(acceleF) X(acceleD)
// PATH系最高速度群: pathSpeedSet=1のときPATH系4方式で使う直線速度・横加速度・加減速度
#define SPEED_PARAM_UI_PATH_MAX(X) \
    X(maxBstStraight) X(maxLatAccel) X(maxLatAccelR100) X(maxAcceleF) X(maxAcceleD)
// 画面に表示しない未使用項目（shortCut・pathReplayと、3群のR1500～R100の速度）
#define SPEED_PARAM_UNUSED_COUNT 35

// asignVelocity()で使う速度群
typedef enum
{
    SPEED_TABLE_DISTANCE = 0, // DISTANCE/SLIP（bstStraight・distLatAccel・distLatAccelR100）
    SPEED_TABLE_PATH,         // PATH群（pathBstStraight・pathLatAccel・pathLatAccelR100）
    SPEED_TABLE_PATH_MAX      // PATH系最高速度群（maxBstStraight・maxLatAccel・maxLatAccelR100）
} SpeedTableId;

typedef struct
{
#define SPEED_PARAM_MEMBER(member, initial, label, step, minimum, maximum, unit, metadata) float member;
    SPEED_PARAM_FIELDS(SPEED_PARAM_MEMBER)
#undef SPEED_PARAM_MEMBER
} speedParam;

typedef enum
{
#define SPEED_PARAM_INDEX(member, initial, label, step, minimum, maximum, unit, metadata) SPEED_PARAM_##member,
    SPEED_PARAM_FIELDS(SPEED_PARAM_INDEX)
#undef SPEED_PARAM_INDEX
    TARGET_SPEED_PARAM_COUNT
} SpeedParamIndex;

#define SPEED_PARAM_STORAGE_SCALE 100.0F
#define SPEED_PARAM_STORAGE_FORMAT "%04d,"
#define SPEED_PARAM_STORAGE_READ_FORMAT "%04hd,"
#define SPEED_PARAM_STORAGE_FIELD_BYTES 5U

#define SPEED_PARAM_LEGACY_COUNT 19 // 旧形式targetSpeeds.txtの項目数

_Static_assert(TARGET_SPEED_PARAM_COUNT == 54, "targetSpeeds.txt must retain its 54-field format");
_Static_assert(SPEED_PARAM_distLatAccel == 48, "lateral acceleration fields must follow the previous 48 fields");
_Static_assert(SPEED_PARAM_distLatAccelR100 == 51, "R100 lateral acceleration fields must follow the previous 51 fields");
_Static_assert(SPEED_PARAM_pathBstStraight == SPEED_PARAM_LEGACY_COUNT, "new fields must follow the legacy 19 fields");
_Static_assert(sizeof(speedParam) == 54U * sizeof(float), "speed parameter layout changed");

//====================================//
// グローバル変数の宣言、定義
//====================================//

//====================================//
// プロトタイプ宣言
//====================================//

#endif // SPEED_PARAMETERS_H_
