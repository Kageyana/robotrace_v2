# bin保存とPC側CSV変換

> 2026-10-16、保存形式を[自己記述RLOG v2](self-describing-log.md)へ更新した。PCはファイル内の列定義から復元し、保存列の追加・削除・順序変更で変換器を更新しない。旧RLOG v1の6形式対応は廃止した。以下の6形式検証・実ログ13268～13272は移行前の記録。

2026-10-15のユーザー指示により、走行終了後・起動時の機体側CSV変換を廃止した。走行終了時のキュー排出、最終書込、閉路検証、CRC・メタデータ保存、truncate/sync/close/renameによる番号付きbin確定は維持する。オートスタートの走行間解析も従来どおりbinから行う。

`control.c`の通常起動・手動終了・5走終了・打切り・緊急停止ではCSVを生成しない。終了時は保存状態を確認して時間・終了結果を表示する。2026-10-24の整理で旧API自体も削除した。機体内解析は`logSourceOpen`・`logSourceMetadata`・`logSourceNext`による現行bin専用の型付き読込を使う。

起動時の`logPrepareBinaryStorage()`はbinのヘッダCRC・対応スキーマ・実長を確認し、未確定tmpを検出する。記録全件のCRC検証は解析元を開く時とPC変換時に行う。tmp/partを自動昇格・削除しない。ヘッダまたはI/O不正では開始を禁止し、初期表示に`SD BIN invalid`、tmp検出時は`SD TMP kept`を表示する。機体側の選択一覧はbinだけを扱う。CSVへの読込フォールバックは行わず、採番時には既存csv/bin/tmp/partの予約番号を保護する。PC未取込原本を失わないため古いログの自動削除は廃止した。

## PCの取込

実装先は`C:\tools\AutoCopyCsvFromSd`。既存スクリプト名、`RT_LOG`ラベル、2秒ポーリング、CSV保存先`F:\Dropbox\Document\robotrace\Log\v2`を維持する。通常起動では追加フォルダ`D:\robotrace\STLink-bluetooth\BLE_log`直下の番号付きbinも監視する。追加フォルダはサイズ・更新時刻が2秒以上変わらないことを確認してから同じ全CRC検証・保存手順へ進む。全監視先を列挙後、先に検出し準備できたものから取り込み、同じ周期で初検出したものは作成時刻・フルパス順とする。2秒以内の厳密な到着順は保証しない。

1. SDの番号付きbinを`temp/<入力SHA256>/<番号>.bin`へコピーし、SHA256照合する。
2. 同梱の`RlogToCsv.exe`でヘッダ・全記録・メタデータCRC、対応形式、実長、ファイル名とヘッダ番号を検証する。
3. 同じtemp内へCSVを生成する。保存済みメタデータ・列順・末尾カンマ・CRLF、速度外れ値処理、曲率・クロス補正、保存方位と符号付き距離差によるXYを維持する。
4. 保存先内の作業コピーをSHA256照合し、上書き不可のrenameで正式CSVを公開する。
5. 保存先CSVとSD入力を再照合した後だけSD側原本を削除する。temp内の原本binとCSVは保持する。

曲率・クロス補正・XYは、各ログの`encoderPulsePerMeter`を使って計算する。項目がない旧ログには58,019 pulse/mを使う。項目が重複しているか値が不正な場合は変換がエラーで終了する。メタデータがファームの上限4095Bで切り詰められたbinは、取込スクリプトの`-TruncatedMetadataPulsePerMeter`（既定91458）を換算値として変換し、CSVのメタデータ行に`metadataTruncated=1`を付ける（[失敗事例](失敗事例/2026-12-20-log-metadata-overflow-speed-groups.md)）。

同名CSVが同じバイト列なら中断後の再取込を完了できる。違えば上書き・SD原本削除をしない。CRC不正・未知スキーマ・コピー失敗時も原本を保持する。旧CSVは変換せず取込可能。設定、tmp、part、番号以外のCSVは対象外。二重監視をmutexで防止する。

追加フォルダ側も正常保存・照合後だけ原本を削除し、temp原本は保持する。同番号の後着ログは同じCSVなら取込完了とし、異なるCSVなら上書き・原本削除をしない。`-WatchFolders`で追加先の変更、PowerShellから`-WatchFolders @()`でSDのみの監視ができる。追加先がなくてもSD監視は続ける。失敗ファイルは30秒後に再試行し、他の取込を妨げない。

`-SourceFolder <フォルダ> -NoDeleteSource`で原本保持の1回取込ができ、このモードでは追加監視を使わない。`-NoDeleteSource`は通常監視のSD・追加フォルダにも適用する。通常監視にPython・MATLAB・コンパイラは不要。変換器のソースとRLOG v2ヘッダを同梱する。保存列の追加・削除・順序変更では更新不要。計算列や保存型・コンテナ仕様を変更するときはPC変換器も更新する。

ps1の右クリック「PowerShellで実行」でも起動できる。既存監視が動いていれば二重起動の案内を表示し、Enterまで画面を残す。起動エラーも画面と`temp/startup-error.log`へ記録する。非表示/非対話起動、単発取込、`-NoPause`指定は入力待ちしない。既存監視が起動中なら再実行せずカードを挿せばよい。

現行回帰は`python validation/log_storage/run.py --converter C:/tools/AutoCopyCsvFromSd/RlogToCsv.exe`。機体CSV互換テストに代わり、実保存binの全検証と型付き行・PC出力の数値一致を確認する。

## 確認結果（移行前RLOG v1）

- 通常108/157/183 B・詳細145/194/220 Bの6形式について、実ファームウェアの旧CSV変換をPC上で実行した結果と新変換器のCSVがバイト一致した。90行の非ゼロ診断値、クロス区間、速度外れ値、符号付き保存値を含めた。
- 保全済み実ログ13085（43列・4740行）も同じbinからのPC実行結果がバイト一致した。MinGWのfprintfとsnprintfの丸め差を避け、浮動小数点セルは機体と同じsnprintfで整形する。丁度半分となる値も6形式の回帰入力へ追加した。
- ヘッダ/記録/メタデータCRC破損、未知スキーマ、短い入力を拒否し、正式CSVを作らないことを確認した。
- Windows PowerShell 5.1でコピー・変換・保存後削除、原本保持オプション、同名不一致、同名一致の再試行、CRC失敗、旧CSV取込を隔離フォルダで確認した。設定・tmpを保持した。
- 新しい通常/詳細ホストテストでbin保存後・起動確認後の原本不変、CSV未生成、番号一覧の重複排除、ヘッダ/I/O失敗時の開始禁止を確認した。既存保存・全6形式互換・自動走行/CSV/PATH回帰も成功した。
- Debug/Release×通常/詳細、DebugMarkerのビルド成功。制御周期・PID・SPIクロック・安全判定・保存スキーマは変更していない。新規warningなし。
- 通常Debug版を書込み・全照合・起動済み。ELF SHA256は`8aaab49df42d4d39a97e3bc5e8ca29d741e5033f6c785b1dd19e360901dcc595`。リセットなしの起動後確認でinitMSD=1、initIMU=1、logRecoveryReady=1、modeLOG=0、logTempOpen=0、FatFsロック=0、start/autoStart=0、PWM=0/0、CFSR/HFSR=0を確認した。旧CSV変換関数は最終ELFへリンクされていない。ログI/O共有RAMは0x1800 B、スタック予約0x2000 Bを維持した。

PCとARMでは数学ライブラリや浮動小数点計算の違いがあるため、派生値の最下位桁までのクロスCPUバイト一致は保証しない。

## 2026-10-16 実カードの自動取込

RT_LOGカードをG:として自動認識し、13268～13272の5本のbinからCSVを生成・保存した。PRIMARY/PATH/SHORTCUT/DISTANCE/SLIPのrun番号1～5で、各binのヘッダ・記録・メタデータCRC、temp原本のSHA256、CSV行数・72列、tempと保存先の全バイト一致を確認した。行数は4670/4740/4739/4719/4704。全ログのemcStopは0だが、この確認だけで走行性能・ゴール位置の検証完了とはしない。

旧CSV13263～13266も取込成功。13267では一度rename時にファイル使用中エラーが記録されたが、保全済みtempと保存先CSV（1,919,325 B）の全バイト一致を確認した。確認時にはカードが未接続だったため、13267のSD側原本削除は未確認。原本が残っていれば次回挿入時に同一内容の照合から再試行できる。ファイルを占有したプロセスは未特定。

詳細はローカルの`robotrace_v2/build/pc-log-import/actual-card-import-13268-13272.json`へ記録した。

ローカル検証入力・実行ログ・結果は`robotrace_v2/build/pc-log-import/validation/`に保全する。テストとbuildは既存Git管理対象外方針に従う。

## 2026-10-16 自己記述RLOG v2の実カード取込

ユーザーによる書込み・実走行後、RT_LOG（G:、exFAT）の13288～13297を自動取込した。全10本がv2・72列で、ヘッダ/記録/列定義/メタデータCRC、期待行数、CSV全行の列数・有限値・CRLF、tempと保存先の全バイト一致、temp原本SHA256を確認した。5走×2セットがPRIMARY/PATH/SHORTCUT/DISTANCE/SLIPの順で記録され、全emcStop=0、両一次ログの閉路検証が成功した。

正式CSV保存後、SD上の該当bin/CSVは削除済み。temp原本とCSVは保持され、変換器stderrは空だった。詳細は[自己記述ログの実機確認](self-describing-log.md)と`robotrace_v2/build/rlog-v2/actual-card-import-13288-13297.json`。これは保存・解析を伴う連続走行・取込の確認であり、性能改善率や経路精度の評価ではない。
