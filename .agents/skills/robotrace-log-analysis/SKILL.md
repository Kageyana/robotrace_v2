---
name: robotrace-log-analysis
description: ロボトレース走行ログの健全性確認、XY・速度・角速度・スリップの解析、同方式比較、autoStart 5走比較、可視化に使う。
---

# 走行ログ解析

## 実行前と入力

[共通事前確認](../../../doc/skill-execution-preflight.md)と[解析の注意点](references/failure-prevention.md)を読む。単独診断・同方式比較・自動5走系列のどれを行うか決め、ユーザー指定番号・基準一次・物理観測を保持する。

- CSVは`F:\Dropbox\Document\robotrace\Log\v2`。原本binはPC取込用`C:\tool\AutoCopyCsvFromSd\temp`を確認する。原本を変更せずSHA256を記録する。
- SDも照合する場合は[SD接続手順](../robotrace-sd-settings/references/failure-prevention.md)を先に読む。Get-PSDriveで候補を確認し、必要権限の対象限定読取で`System.IO.DriveInfo`のRT_LOGラベルと実ファイルを照合する。Get-Volume/CIMを使わない。bin不在ならCSV検査済みと全CRC未照合を分けて報告する。
- 現CSVはUTF-8・カンマ区切り、1行目が`key=value`メタデータ、2行目が列名、3行目以降がデータ。旧形式は実ヘッダから識別し、列名で解決する。
- 現行の方式別スキーマ・列数・レコード長は[AGENTS.mdのログ仕様](../../../AGENTS.md#7-ログと検証)と`robotrace_v2/Core/Inc/log_schema.h`を参照する。過去の固定列数を新ログへ適用しない。

## 解析手順

1. ファイル番号・範囲・件数・欠番、行幅・有限性・期待行数、保存終了状態を確認する。空/不正ログは番号と理由を残す。binがあればスキーマ・実長・全CRCを別に確認する。
2. 方式、要求方式、run番号、一次/SLIP参照、ビルド、速度表・加減速・先行減速、PID/FF、電圧、校正を一覧化する。欠けた設定は推測で埋めない。
3. 正常終了・ユーザー/動画の板内完走確認・PATH経路元の適格性を分ける。`emcStop=0`や小さい内部偏差だけで物理完走としない。
4. 時刻・生車輪距離・補正距離を分け、速度追従、旋回、マーカー、停止、XYを解析する。各方式で有効な診断だけ使う。
5. 同方式・同条件で比較する。autoStartは`primaryLogNumber`とrun番号1～5で系列を作り、欠落/失敗系列は採用比較から除外して診断用に残す。5連番だけで所属を決めない。
6. 入力・仮定・除外・指標・図・結論・未確認事項を`analysis/`へ保存する。スクリプトは`analysis/script/`、名前は対象番号と内容が分かるものにする。

## 主な列の解釈

| 列 | 単位・意味 |
| --- | --- |
| `cntlog` | ms、U16。確認できた65535→0だけ展開する |
| `encCurrentN/L/R`、`targetSpeed` | pulse/ms。`PULSE_MILLIMETER`で割るとm/s |
| `encTotalL/R` | 生累積pulse。記録間隔・物理進捗の確認に使用 |
| `encTotalOptimal` | 補正距離pulse。マーカー補正で後退し得る |
| `gyroVal_*`、`imuAngle_*` | deg/s、deg。Zは保存1ms積算角度を使い、疎なgyro再積分と区別 |
| `acceleVal_*` | g、重力を含む校正後値。m/s²は`GRAVITY_MPS2`を掛ける |
| `imuTemp_C`、`motorCurrentL/R` | °C（-999無効）、A。最新取得値であり行ごとの新規取得を意味しない |
| `x/y` | mm、生左右平均距離＋保存角度による派生計算版2。融合後自己位置ではない |
| `xCorrected/yCorrected` | mm、PC変換時にログだけから補正した座標（`xyCorrection`=laps/goal/slip）。周回が重なるのは地図へ合わせた結果でもあり、物理的な追従成功の根拠にしない。補正は2026-12-30の試作で取りやめ、今の変換器には含まれないため、通常のCSVにはない |
| `ROC`、`filteredROC_mm` | 瞬時推定半径と計画一次半径[mm]。後者の0は未定義 |
| `courseMarker` | 右1・左2・クロス3。右検出件数とSG加算数は異なる |
| `lineTraceCtrl` | `lineTraceOmegaFBCtrl.pwm`。開始前の同名PIDと区別する |

一次/DISTANCE/SLIPでは`lineKpUsed/lineKdUsed`と左右輪目標を使う。ヘッダの終了ゲインやPID後に変化し得る共通targetSpeedから使用周期を決めつけない。[ライン診断](../../../doc/line-control-log.md)・[計画ROC切替](../../../doc/plan-roc-gain.md)参照。

PATH系では`pathErrorY_mm`は接線に対する横偏差で世界Y差ではない。`pathState`、操舵3成分、補正区間量、`pathPlanX/Y_mm`、前後進捗診断を照合する。候補数値は以前の値が残り得るためvalid/age/理由を併用する。区間Delta/Countとヘッダ累積値を混同しない。[進捗補正](../../../doc/path-progress-correction.md)・[停止後XY](../../../doc/path-xy-log.md)参照。

スリップは現行ACTIVE_V2のフラグbit0=縦、bit1=採用横、bit2=Yaw不整合。PATH系にスリップ9列はなく、一次系にも有効性・区間ON時間は保存されない。記録件数率を時間率と呼ばず、未記録を正常0で埋めない。旧SHADOW/Candidate列の解析は当時のメタデータと[導入時資料](../../../doc/slip-detector-v2.md)・[横候補の履歴](../../../doc/slip-lateral-candidate.md)を必要時だけ読む。

## XY・動画・採否

スリップ正解ラベルは[評価方針](../../../doc/slip-evaluation-policy.md)に従う。最初に一次基準との差を評価し、明確な動画があれば動画、不確定ならXYを採用する。走行単位ラベルを局所イベントの正解へ変換しない。動画を扱う場合だけ参照の「動画計測」を読む。

制御変更の採否は[チューニングSkill](../robotrace-tuning/SKILL.md)に従う。解析のみの依頼でファーム・SD設定を変更しない。ホスト再生が実停止や逸脱を再現しない場合、その成功を改善効果の根拠にしない。
