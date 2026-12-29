---
name: robotrace-sd-settings
description: robotrace_v2のSD設定ファイルの読書き・修復・形式変更、ログ番号管理、bin保存とPC取込・復旧を確認するときに使う。
---

# SD設定・保存・復旧

## 実行前

[共通事前確認](../../../doc/skill-execution-preflight.md)と[SD接続・I/O・復旧の注意点](references/failure-prevention.md)を読む。実カードの操作前にドライブを確定し、対象をバックアップする。有効なSD設定はコード既定値より優先する。

設定はSDの`./setting/`配下。基本はヘッダなしASCII数値。欠落・不正内容の修復とopen/read/closeのI/Oエラーを区別する。一般の数値設定は有効項目を保持し、不正/不足を既定値で補うが、auto_runとlsvalには下記の例外がある。実装に異なる挙動があれば差を明示する。

## 設定形式

| ファイル | 保存形式・意味 | 実装 |
| --- | --- | --- |
| `line.txt`、`yawRate.txt` | P/I/Dの3整数、`%03d,%03d,%03d`、改行なし | `PIDcontrol.c`の`read/writePIDparameters` |
| `speed.txt`、`lineomega.txt` | BASE P/I/D→CURVE P/I/Dの6整数、各3桁、0～255 | `read/writeControlGainProfiles` |
| `speed_ff.txt` | BASE→CURVEの2整数、各3桁、0～255、Crr×1000 | 同上 |
| `targetSpeeds.txt` | 54項目、各`%04d,`、実値×100、末尾カンマあり、改行なし | `control.c`、`speedParameters.h` |
| `shortcut.txt` | 7整数、下記の順、改行なし | `pathFollower.c`の`read/writeShortcutSettings` |
| `imu_temp.txt` | 符号付き整数、deg/s/°C×1000000、-100000～100000、改行なし | `SDcard.c`・`IMU.c` |
| `lsval.txt` | max[0～9]→min[0～9]の20整数、各`%04u,`、改行なし | `lineSensor.c`の`read/writeLinesenval` |
| `auto_run.txt` | 2～5走目の`runNumber,mode`、PATH系は`runNumber,mode,speedSet`も可。1行ずつ | `autoRun.c`・`SDcard.c` |
| `analysis.txt` | 解析済みログ番号、5桁ゼロ埋め | `courseAnalysis.c`の`save/getLogNumber` |
| `lognum.txt` | 次の保存番号、5桁ゼロ埋め | `SDcard.c`の`read/writeSavedLogNumber` |

### PID・速度FF

BASE/CURVEの方式対応は[モード別ゲイン](../../../doc/mode-control-gains.md)を参照する。正常な旧3項目PID/1項目FFは既存値を両組へ継承して拡張する。有効な他項目を保持し、I/Oエラーでは自動上書きしない。UIのGrpは編集組を選び、値変更で両組を即時保存する。実走の直線用一時ゲインを保存設定へ書かない。`yaw.txt/dist.txt`は使用しない。

旧3項目の`readPIDparameters()`はopen/read失敗でも修復書込みを試み、close結果も検査していない。グループ設定のI/O保護と同じ挙動ではない。パーサー改修時はこの差を明示し、I/Oエラーを内容破損へ一律変換しない。

### 速度・経路

`targetSpeeds.txt`の正本は`SPEED_PARAM_FIELDS`。先頭19項目は`search,stop,bstStraight,bst1500,bst1300,bst1000,bst800,bst700,bst600,bst500,bst400,bst300,bst200,bst100,acceleF,acceleD,shortCut,decelLeadMm,pathReplay`、続く35項目は`pathBstStraight～pathBst100,distAcceleF,distAcceleD,maxBstStraight～maxBst100,maxAcceleF,maxAcceleD,pathSpeedSet,distLatAccel,pathLatAccel,maxLatAccel,distLatAccelR100,pathLatAccelR100,maxLatAccelR100`。`shortCut`・`pathReplay`と3群のR1500～R100の速度は未使用で保存位置だけ残す。旧48項目は横加速度6項目を既定値で補う。旧51項目はR100用の3項目へ同じ群の横加速度を引き継ぐ。速度はm/s、加速度はm/s²、decelLeadはmm。旧19項目は有効値を保持し、`pathBst*/maxBst*`へ同じファイルの`bst*`、`maxAccele*`へ`acceleF/acceleD`を引き継ぎ、残りを既定値で補う。旧18項目はさらにpathReplay既定値を補う。群と使用方式は[速度パラメータ群](../../../doc/speed-parameter-groups.md)、許容範囲・UI刻みはヘッダで確認する。

`shortcut.txt`の順序は`maxLevel,lookaheadBaseMm,lookaheadPerMpsMm,Klateral_x100,Kheading_x100,lineAlpha_x1000,lineThetaGain_x1e9`。書式は`%u,%03u,%03u,%04u,%04u,%03u,%04u`。既定値は`pathFollower.h`を参照し、旧6項目には方位補正ゲインを補う。保存倍率とUI表示の実値を混同しない。

### 自動走行・校正・番号

- auto_runはDISTANCE/SLIP/PATH/SHORTCUT/PATH_CURVE/SHORTCUT_CURVEを受理する。既定順はAGENTS.md参照。3番目の速度群`PATH`/`MAX`はPATH系4方式だけ指定でき、省略は画面のPATH SETに従う。DISTANCE/SLIPへの指定・不明な速度群・4項目以上は不正値として扱う。重複方式は可、重複run・不足行・不正値・依存違反は全体を既定値（速度群の指定なし）へ修復する。読込上限は終端を含め192B。SLIP直前はDISTANCEに限り、2走目SLIPは不可。I/Oエラーでは上書きせず、読込/修復失敗は自動開始禁止。起動時読込なのでSD編集後は再起動する。
- lsval欠落時は走行前校正が必要。不正校正は走行禁止。RAM上の校正有効性はSD保存成否から独立させ、SDなしでも有効な校正後の手動走行を許可する。
- imu_tempの欠落/不正は0へ作成・修復する。温度取得異常時は当該走行の補正停止。
- lognum欠落/不正/0以下はSD内最大番号+1、なければ1。採番は同番号のcsv/bin/tmp/partを予約対象として衝突を避ける。

## 保存・取込と検証

機体は番号付きtmpに記録し、`endLog()`でCRCを含め確定してbinへrenameする。機体のCSV変換は使用しない。機体解析は`logSource.h`の型付きbin API、PC取込は[PC側変換](../../../doc/pc-binary-log-import.md)を参照する。列数と診断の意味はログ解析Skillに集約する。

`boost_%05d.csv`は`WRITE_BOOSTSPEED_LOG`有効時だけの速度計画出力（`index,boost_speed`、速度`%.3f`）で、走行ログとは分ける。

設定変更は対象の再読込・バイト数・改行・他設定SHAを確認する。パーサー変更は正常・旧形式・欠落・部分破損・範囲外・余分項目とI/O故障を区別して確認し、Debug/Releaseをビルドする。初回実機保存・再起動・再読込は別途確認する。

保存形式変更は実writer/reader、全CRC、通常/詳細×方式、既存列・設定メタデータ・計画の保持を検証する。実在する入口は`validation/log_storage/run.py`等から選び、古いfixtureのサイズやCLIを流用しない。PC検証では配置済み変換器を確認してから`--converter <実体>`を使う。独立復号の成功を実PC変換器の確認済みとしない。
