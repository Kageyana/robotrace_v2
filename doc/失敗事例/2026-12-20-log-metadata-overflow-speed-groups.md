---
type: machine-failure
date: 2026-12-20
task: 速度パラメータの3群化（DISTANCE系・PATH群・PATH系最高速度群）
status: open
severity: high
---

# 速度パラメータの追加でログメタデータが4096Bを超え、解析でエラー-5になる

## 確認した事実

- 速度群を追加したファームでは、手動解析・自動走行の解析ともにエラー-5が出た（ユーザー報告）。
- 変更前のログ14366（PATH_CURVE）のメタデータは、CSV先頭行で3963Bあった。メタデータの保存先`columnTitle`は`LOG_COLUMN_TITLE_BUFFER_SIZE=4096`で、`logBinaryDecodeHeader()`も`metadataBytes<4096`を要求する。
- 変更では`tgtParam.*`のメタデータを15項目から44項目へ増やした（約800B増）。
- `setLogHeaderStr*()`は`strncat`で黙って切り詰める。末尾の距離・一次経路検証の項目と終端の`\n`が失われ、CRCは切り詰め後の内容で計算されるため保存自体は成功する。
- `logSourceOpen()`はメタデータ末尾が`\n`でないと`FR_INVALID_OBJECT`を返す。PATH系の経路生成は開けないと-5、DISTANCEの解析は-4になる。

## 原因

メタデータの残り容量（約130B）を確認せずに項目を追加した。切り詰めを検出する仕組みがなく、保存時に失敗せず、次の解析で初めて表に出た。

## 対処

- `tgtParam.*`は変更前と同じ15キーに戻し、その走行の計画で使った群の値（DISTANCE/SLIP/一次はDISTANCE群、PATH系は計画時の群）を出力するようにした。PATH系ログだけ`pathSpeedSetUsed`（約20B）を追加した。
- 問題のファームで保存したログは、機体の解析元として使えない。修正版を書き込んだ後に一次走行を取り直す。
- 該当ログは14369～14371（メタデータ4095B、改行と`encoderPulsePerMeter`なし）。PC取込`C:\tools\AutoCopyCsvFromSd`の変換器は、長さ4095Bで改行がないメタデータだけを受理し、欠落した換算値は取込スクリプトの`-TruncatedMetadataPulsePerMeter`（既定91458）を使ってCSV化するようにした。CSVのメタデータ行には`metadataTruncated=1`と`encoderPulsePerMeterAssumed`が付く。
- 未検証: 修正版での実ログ保存と解析成功。

## 今後の予防策

- メタデータへ項目を追加する前に、最新の実ログのメタデータ長と4096Bの差を確認する。2026-12-29の確認では、PATH系の実ログの最大は4048B（14516、残り47B）で、以前書いた「約110B」より少なかった。長さはブランチ名や値の桁数でも変わる。同日に`latAccel`（約15B）を追加し、残りは約30Bの見込み。次に項目を足すときは、先に既存の項目を減らす。同日の実走ではPATH_CURVEで4075Bになった。`latAccelR100`（19B）を足すときに、読む側のない固定文字列2項目（48B）をやめ、残りは約50Bの見込み。
- 切り詰めを保存時に検出して警告する仕組みは未実装（`setLogHeaderStr*()`が切り詰めを返さない）。

## 関連

- [速度パラメータ群](../speed-parameter-groups.md)
- [ログメタデータ](../log-metadata.md)
