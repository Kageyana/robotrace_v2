---
type: codex-failure
date: 2026-12-18
task: HY0020での走行ログ自動受信の初期設定
status: open
severity: medium
---

# BLE受信待機で実機のログ領域の形式チェックが失敗した

WindowsでHY0020とのペアリングとCMSIS-DAPの応答を確認した後、常駐タスクが `DK autonomous download error 1` を繰り返した。書き込み済みELFの控えがなく、通常のDebugビルド出力を参照していた。ELFが示す `0x20000088` のRAM位置で、HY0020の形式検査が失敗した。検査対象は16バイト識別子・版・容量・全体サイズで、検査に通るまで受信制御領域へは書き込まない。旧ファームとDebug ELFの不一致が有力だが、書き込み前のFlashとRAMヘッダを取得していないため、旧配置と不一致項目は未確定。

22:18、常駐タスク経由でDebug ELFを書き込み、314,548バイトの照合と `CORE_STATE=running` を記録した。常駐タスクが保持した `current.elf` とDebug ELFのSHA-256はともに `ba45357c927208e4a27faa7aa41b0a6815aa4c9dd591bbbb9910864dffbf6ac3`。22:18:31に同じRAMアドレスで形式検査を通過し、SDログの確定待機に入った。22:20:47にBLEが切断されたが、再接続後の22:22:00に一次走行の `14262.bin` を809,299バイト受信し、全ファイルCRC一致で保存した。受信ファイルのRLOG内部CRCも全件一致した。証跡は `%LOCALAPPDATA%/robotrace-agent/agent.log` と同ディレクトリの `current.json`、`sessions/session-26477fc4.json`、`sessions/session-eb30a781.json`。実運用の復旧は検証済み。旧RAMで失敗した項目の特定はopenのまま。

初回設定では、実機へ照合済みのELFを受信に使用する。通常のビルド出力を変更した場合は、前回書き込みの控えを使う。再発時に原因の確定が必要なら、リセットや書き込みの前に実機Flashとログ領域の生ヘッダを保全する。形式検査は維持する。復旧は `Waiting for the SD log to be finalized` と、次回走行後のbin保存・全ファイルCRCで確認する。
