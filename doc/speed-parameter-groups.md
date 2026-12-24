# 速度パラメータ群

速度・加減速度の設定は、機体ディスプレイの`No.1`（Speed param）で次の4群に分けて調整する。定義は`speedParameters.h`の`SPEED_PARAM_FIELDS`と`SPEED_PARAM_UI_*`を基準にする。

| 群（画面の表示名） | 項目（メンバー） | 使用する走行方式 |
| --- | --- | --- |
| 共通（COMMON） | `search`、`stop`、`decelLeadMm`、`pathSpeedSet` | 一次走行速度、ゴール後の速度（2026-12-24から未使用。ゴール直後に目標0にする）、全2次走行の減速先行距離、PATH系で使う群の選択 |
| DISTANCE系（DISTANCE） | `bstStraight`、`bst1500`～`bst100`、`distAcceleF`、`distAcceleD` | DISTANCE、SLIP |
| PATH群（PATH） | `pathBstStraight`、`pathBst1500`～`pathBst100`、`acceleF`、`acceleD` | `pathSpeedSet`=PATHのときのPATH系4方式 |
| PATH系最高速度群（PATH MAX） | `maxBstStraight`、`maxBst1500`～`maxBst100`、`maxAcceleF`、`maxAcceleD` | `pathSpeedSet`=MAXのときのPATH系4方式 |

- PATH系4方式はPATH、SHORTCUT、PATH_CURVE、SHORTCUT_CURVE。`pathSpeedSet`はSDに保存され、既定値はPATH群。自動走行では`auto_run.txt`の走ごとの指定を優先する（下記）。
- 曲率別速度の既定値は3群とも`control.h`の`PARAM_BOOST_*`、加減速度の既定値は3群とも`MACHINEACCELE`=3.4m/s²、`MACHINEDECREACE`=3.0m/s²とする。
- DISTANCE/SLIP計画は、以前は加減速度を定数`MACHINEACCELE/MACHINEDECREACE`で制限していた。現在は`distAcceleF/distAcceleD`を使う。既定値は以前の定数と同じ。
- PATH系の速度群は経路速度計画を作るときに決まり、走行中の目標速度の加減速制限にも同じ群を使う。計画を作った後に画面で群を切り替えても、作り直すまで走行には反映されない。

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

PATH・SHORTCUTの固定速度上限（旧`pathReplay`・`shortCut`）は廃止した。PATH系4方式はすべて、選んだ群の曲率別速度表で速度を決め、`PATH_CURVE_MAX_SPEED_MPS`（10m/s）を上限とする。PATH・SHORTCUTでも、先頭点を`search`速度に制限してから加速制約を適用する。

PATH・SHORTCUTとPATH_CURVE・SHORTCUT_CURVEの違いは、速度に使う曲率半径の求め方と、加減速制約後の速度の丸め方だけになる。

## 画面操作

左右で項目を選ぶ。1番目の`Grp`を選んでいるときは上下で群を切り替え、2番目以降を選んでいるときは上下で値を変える。COMMON群の`PATH SET`は上下で`PATH`と`MAX`を切り替える。値はRAMへ即時反映され、手動走行または自動1走目の開始前に`targetSpeeds.txt`へ保存される。保存前に電源を切ると変更は失われる。

## SD保存形式

`targetSpeeds.txt`は48項目、各`%04d,`（実値×100）、末尾カンマあり、改行なし、240B。先頭19項目は旧形式と同じ順序で、その後に次の29項目を続ける。

`pathBstStraight～pathBst100（12項目）,distAcceleF,distAcceleD,maxBstStraight～maxBst100（12項目）,maxAcceleF,maxAcceleD,pathSpeedSet`

`pathSpeedSet`は0（PATH群）または100（PATH系最高速度群）で保存する。先頭19項目の`shortCut`（17番目）と`pathReplay`（19番目）は未使用で、旧形式ファイルの読込位置を保つために保存位置だけ残している。画面には表示しない。

旧19項目のファイルを読むと、`pathBst*`と`maxBst*`には同じファイルの`bst*`の値、`maxAcceleF/maxAcceleD`には`acceleF/acceleD`の値が入る（旧形式ではPATH系とDISTANCEが同じ速度表、PATH系が`acceleF/acceleD`を使っていたため）。`distAcceleF/distAcceleD/pathSpeedSet`は既定値で補う。その後48項目で書き直される。

## ログメタデータ

メタデータは4096B未満に収める必要があり、変更前の時点で約3960B使っていた。全群の値は出力せず、変更前と同じ15キー（`tgtParam.bstStraight`～`tgtParam.bst100`、`tgtParam.acceleF`、`tgtParam.acceleD`、`tgtParam.decelLeadMm`）に、その走行の計画で使った群の値を出力する。

| ログの方式 | `tgtParam.bst*` | `tgtParam.acceleF/acceleD` |
| --- | --- | --- |
| 一次・DISTANCE・SLIP | DISTANCE群の`bst*` | `distAcceleF/distAcceleD` |
| PATH系（`pathSpeedSetUsed=0`） | PATH群の`pathBst*` | `acceleF/acceleD` |
| PATH系（`pathSpeedSetUsed=1`） | PATH系最高速度群の`maxBst*` | `maxAcceleF/maxAcceleD` |

`pathSpeedSetUsed`はPATH系ログだけに出力する。使わなかった群の値はログに残らないので、SDの`targetSpeeds.txt`で確認する。経緯は[失敗事例](失敗事例/2026-12-20-log-metadata-overflow-speed-groups.md)を参照する。
