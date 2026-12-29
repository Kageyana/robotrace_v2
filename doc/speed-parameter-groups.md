# 速度パラメータ群

速度・加減速度の設定は、機体ディスプレイの`No.1`（Speed param）で次の4群に分けて調整する。定義は`speedParameters.h`の`SPEED_PARAM_FIELDS`と`SPEED_PARAM_UI_*`を基準にする。

| 群（画面の表示名） | 項目（メンバー） | 使用する走行方式 |
| --- | --- | --- |
| 共通（COMMON） | `search`、`stop`、`decelLeadMm`、`pathSpeedSet` | 一次走行速度、ゴール後の速度（2026-12-24から未使用。ゴール直後に目標0にする）、全2次走行の減速先行距離、PATH系で使う群の選択 |
| DISTANCE系（DISTANCE） | `bstStraight`、`distLatAccel`、`distLatAccelR100`、`distAcceleF`、`distAcceleD` | DISTANCE、SLIP |
| PATH群（PATH） | `pathBstStraight`、`pathLatAccel`、`pathLatAccelR100`、`acceleF`、`acceleD` | `pathSpeedSet`=PATHのときのPATH系4方式 |
| PATH系最高速度群（PATH MAX） | `maxBstStraight`、`maxLatAccel`、`maxLatAccelR100`、`maxAcceleF`、`maxAcceleD` | `pathSpeedSet`=MAXのときのPATH系4方式 |

- PATH系4方式はPATH、SHORTCUT、PATH_CURVE、SHORTCUT_CURVE。`pathSpeedSet`はSDに保存され、既定値はPATH群。自動走行では`auto_run.txt`の走ごとの指定を優先する（下記）。
- 直線速度の既定値は3群とも`control.h`の`PARAM_BOOST_STRAIGHT`、横加速度の既定値は3群ともR300以上用・R100用の両方が`PARAM_LATERAL_ACCEL`=10m/s²（設定範囲1～30m/s²、画面の刻み0.5m/s²）、加減速度の既定値は3群とも`MACHINEACCELE`=3.4m/s²、`MACHINEDECREACE`=3.0m/s²とする。
- DISTANCE/SLIP計画は、以前は加減速度を定数`MACHINEACCELE/MACHINEDECREACE`で制限していた。現在は`distAcceleF/distAcceleD`を使う。既定値は以前の定数と同じ。
- PATH系の速度群は経路速度計画を作るときに決まり、走行中の目標速度の加減速制限にも同じ群を使う。計画を作った後に画面で群を切り替えても、作り直すまで走行には反映されない。

## 旋回の目標速度

`asignVelocity()`が、計画に使う曲率半径R[m]と、選んだ群の2つの横加速度（`*LatAccel`と`*LatAccelR100`）[m/s²]・直線速度から求める。

`目標速度 = min(直線速度, sqrt(a × R))`

- aは、R300以上で`*LatAccel`、R100で`*LatAccelR100`とする。R100～R300は、速度の2乗がRに対して直線になるように補間する（横加速度は曲率1/Rに対して直線になる）。
- 2つに同じ値を入れると、全半径で`sqrt(a × R)`になる（1値だったときと同じ速度）。
- `*LatAccelR100`が`*LatAccel`の3倍を超えると、R100の速度がR300を上回る。この場合はR300の速度で頭打ちにする。
- R2800以上（`ROC_STRAIGHT_TH`）とクロス前後の直線扱いの区間は、横加速度によらず直線速度にする。
- R100（競技規定の最小半径）未満はR100として計算する。半径の推定値が0に近い点で停止しないようにするため。
- 求めた速度に、先行減速・加減速度の制約・10m/sの上限を従来どおり適用する。SLIPの増減速も従来どおりDISTANCEの計画に掛ける。
- 以前の曲率別速度表（R1500～R100の11段階）は使わない。段の境目で速度が不連続に変わり、同じ段の中では半径の小さい側ほど横加速度が大きかった。
- 値の目安とシミュレータでの比較は[検証結果](lateral-accel-speed.md)を参照する。2値の設定は実機で未確認。

## 自動走行での速度群

`setting/auto_run.txt`のPATH系の行には、3番目の項目で速度群を指定できる。`PATH`はPATH群、`MAX`はPATH系最高速度群を使う。省略した行は、その走の速度計画を作るときの画面のPATH SETに従う。DISTANCE・SLIPの行には指定できない（指定するとファイル全体が不正として既定値へ修復される）。

```text
2,DISTANCE
3,SLIP
4,PATH,PATH
5,SHORTCUT_CURVE,MAX
```

手動走行では常に画面のPATH SETを使う。走行で実際に使った群はログの`pathSpeedSetUsed`で確認する。

## PATH系の速度上限

PATH・SHORTCUTの固定速度上限（旧`pathReplay`・`shortCut`）は廃止した。PATH系4方式はすべて、選んだ群の直線速度と横加速度で速度を決め、`PATH_CURVE_MAX_SPEED_MPS`（10m/s）を上限とする。PATH・SHORTCUTでも、先頭点を`search`速度に制限してから加速制約を適用する。

PATH・SHORTCUTとPATH_CURVE・SHORTCUT_CURVEの違いは、速度に使う曲率半径の求め方と、加減速制約後の速度の丸め方だけになる。

## 画面操作

左右で項目を選ぶ。1番目の`Grp`を選んでいるときは上下で群を切り替え、2番目以降を選んでいるときは上下で値を変える。COMMON群の`PATH SET`は上下で`PATH`と`MAX`を切り替える。値はRAMへ即時反映され、手動走行または自動1走目の開始前に`targetSpeeds.txt`へ保存される。保存前に電源を切ると変更は失われる。

## SD保存形式

`targetSpeeds.txt`は54項目、各`%04d,`（実値×100）、末尾カンマあり、改行なし、270B。先頭19項目は旧形式と同じ順序で、その後に次の35項目を続ける。

`pathBstStraight～pathBst100（12項目）,distAcceleF,distAcceleD,maxBstStraight～maxBst100（12項目）,maxAcceleF,maxAcceleD,pathSpeedSet,distLatAccel,pathLatAccel,maxLatAccel,distLatAccelR100,pathLatAccelR100,maxLatAccelR100`

`pathSpeedSet`は0（PATH群）または100（PATH系最高速度群）で保存する。先頭19項目の`shortCut`（17番目）と`pathReplay`（19番目）は未使用で、旧形式ファイルの読込位置を保つために保存位置だけ残している。画面には表示しない。

旧19項目のファイルを読むと、`pathBst*`と`maxBst*`には同じファイルの`bst*`の値、`maxAcceleF/maxAcceleD`には`acceleF/acceleD`の値が入る（旧形式ではPATH系とDISTANCEが同じ速度表、PATH系が`acceleF/acceleD`を使っていたため）。`distAcceleF/distAcceleD/pathSpeedSet`は既定値で補う。その後54項目で書き直される。

51項目のファイルを読むと、R100用の3項目へ同じ群の横加速度を入れて書き直す。目標速度は変わらない。

48項目のファイルを読むと、横加速度6項目だけを既定値で補って書き直す。旧速度表からの換算はしない。`bst1500`～`bst100`、`pathBst1500`～`pathBst100`、`maxBst1500`～`maxBst100`は未使用だが、値と保存位置は残す。項目の多いファイルを以前のファームウェアで読むと、先頭の48または51項目だけが使われる（48項目の版は元の速度表、51項目の版は1つの横加速度で走る）。

## ログメタデータ

メタデータは4096B未満に収める必要があり、変更前の時点で約3960B使っていた。全群の値は出力せず、変更前と同じ15キー（`tgtParam.bstStraight`～`tgtParam.bst100`、`tgtParam.acceleF`、`tgtParam.acceleD`、`tgtParam.decelLeadMm`）に、その走行の計画で使った群の値を出力する。`tgtParam.bst1500`～`tgtParam.bst100`は、横加速度から求めた各半径の目標速度になる。使った横加速度は`latAccel`と`latAccelR100`に出力する（`latAccel`がないログは旧速度表、`latAccelR100`だけがないログは1値）。

| ログの方式 | `tgtParam.bst*` | `tgtParam.acceleF/acceleD` |
| --- | --- | --- |
| 一次・DISTANCE・SLIP | DISTANCE群の`bst*` | `distAcceleF/distAcceleD` |
| PATH系（`pathSpeedSetUsed=0`） | PATH群の`pathBst*` | `acceleF/acceleD` |
| PATH系（`pathSpeedSetUsed=1`） | PATH系最高速度群の`maxBst*` | `maxAcceleF/maxAcceleD` |

`pathSpeedSetUsed`はPATH系ログだけに出力する。使わなかった群の値はログに残らないので、SDの`targetSpeeds.txt`で確認する。経緯は[失敗事例](失敗事例/2026-12-20-log-metadata-overflow-speed-groups.md)を参照する。
