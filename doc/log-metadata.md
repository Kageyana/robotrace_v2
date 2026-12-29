# ログメタデータ

正本は`robotrace_v2/Core/Src/SDcard.c`の`logBuildMetadata()`。停止後のbin確定時に生成し、PC変換後CSVの1行目へ同じ内容を出力する。形式は従来どおりカンマ区切りの`key=value`、末尾カンマと改行あり。分類の見出しや空行はログへ追加しない。読込側は項目の位置ではなくキー名で解決する。

## 出力順

| 順序 | 分類 | 主な項目 |
| --- | --- | --- |
| 1 | 走行概要・参照ログ | ログ番号、方式、自動走行番号、一次・SLIP・経路参照、短縮レベル、停止理由、終了時マーカー、記録行数、終了時電圧 |
| 2 | ファームウェア識別 | fwVersion、gitCommit、branch、buildDate、buildTime |
| 3 | 記録形式・整合性 | データCRC、スキーマCRC、XY派生版・距離基準、記録目標間隔 |
| 4 | 速度・加減速設定 | tgtParamの15項目と`latAccel`・`latAccelR100`（旋回の目標速度に使ったR300以上用・R100用の横加速度[m/s²]。`latAccelR100`がないログは1値で、全半径に`latAccel`を使った）。`bst1500`～`bst100`は横加速度から求めた各半径の速度。速度・加減速度は走行で使った群の値を`bst*`・`acceleF/acceleD`のキーで出力する。PATH系ログで使った速度群は概要の`pathSpeedSetUsed`。メタデータ全体は4096B未満に収める（2026-12-29のPATH_CURVEの実測は最大4075B。その後の`latAccelR100`の追加と単位2項目の削除で約29B減る見込み）。群と旧ログとの違いは[速度パラメータ群](speed-parameter-groups.md) |
| 5 | PID・速度FF | ラインゲイン切替版、ライン・角速度FB・平均速度PID、速度FF、角速度PID |
| 6 | 経路追従・短縮設定 | shortcutSettings、制御・白線・推定器・進捗・FFの版、先読み、未照合加速保留、喪失停止条件 |
| 7 | 経路追従の結果 | 周期距離、終了時信頼度・観測経過時間・bias、累積進捗補正量・採用数・終了理由 |
| 8 | スリップ検出・計画 | 検出器・計画版、時間窓・遅延・継続時間、縦判定、横判定・候補式、Yaw判定 |
| 9 | IMU校正・温度補正 | ジャイロ倍率、開始時校正の正常性・件数・誤数、Zオフセット、温度校正・補正設定・終了温度 |
| 10 | ライン取得・校正 | 取得版・IRQ優先度、開始時校正の正常性、素子0～9のMax/Minの組 |
| 11 | 距離・一次経路検証 | pulse/m、距離整合性・差分、経路元形式、閉路判定・理由、ゴール検出距離・X位置 |

## 値の意味と互換性

- `optimalTrace`以外のキー・値・単位・数値桁数・出力条件は維持する。例外として、容量を空けるため、値が固定で読む側もなかった`slipLatAlphaUnit`（rad/s2）と`slipLatTangentUnit`（m/s2）の出力を2026-12-29にやめた。単位は変わらない。既存ログは書き換えない。CSVの時系列列とbinレコードの順序・長さはメタデータの順序とは独立する。
- `optimalTrace`は開始時に固定した方式とSLIP参照有無から、`PRIMARY/DISTANCE/SLIP/SHORTCUT/PATH/PATH_CURVE/SHORTCUT_CURVE`の文字列で保存する（例：`optimalTrace=PATH_CURVE,`）。SLIPは内部番号2で、有効なSLIP参照ログ番号がある場合に区別する。手動走行でも実方式名を保存する。
- 機体読込は`logMetadataReadMode()`で方式名の文字列だけを受理し、旧数値表記（`0`、`2.00`等）・未定義名・重複を拒否する。SLIPの内部番号は2。PC解析でもこの文字列対応を使い、`optimalTrace`を直接float/int変換しない。過去走行専用スクリプトの数値前提は、新ログへ適用する前に更新する。
- `requestedMode`と`autoRunNumber`は自動走行の要求方式・走行番号。手動は従来どおり`MANUAL`・0。一次参照やSLIP参照の番号も併せて確認する。
- ライン校正値・IMU校正の正常性と件数・shortcutSettingsは開始時に保持した値。電圧・終了温度・終了状態・累積診断は停止時の値。PIDとtgtParamはメタデータ生成時の値であり、全制御周期で使われた値を保証しない。ラインの周期別値は時系列の`lineKpUsed/lineKdUsed`等を使う。
- 経路・スリップ関連の項目は従来どおり全方式で出力する。方式固有の有効性を確認し、非対象方式の0を観測結果と扱わない。`pathXYVersion`はPATH系だけに出力する。
- 横スリップの`slipLatOn/Off_mps2`と`slipLatCandidateOn/Off_mps2`、距離の`encoderPulsePerMeter`と`distanceScalePulsePerMeter`は既存読込との互換性のため両方を保持する。
- ビルド日時は走行日時ではない。保存された識別情報だけで実機への配置一致を断定しない。
