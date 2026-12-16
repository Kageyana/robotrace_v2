---
type: codex-failure
date: 2026-11-23
task: "SD保存後のBLEログ転送を開始時だけの受信確認へ変更"
status: resolved
severity: medium
tags:
  - codex/failure
---

# BLE能力照会がOpenOCDのDAP処理と競合した

## 要約

OpenOCD起動後にPCが直接DKの能力を照会したため、OpenOCDの定期ポーリングと同時に同じBleProbe.exchangeを使った。共有のreply Futureが上書きされ、中継が終了した。照会をOpenOCD起動前へ移し、自律転送中は通常DAPの実行を拒否して解消した。

## 発生した状況

- タスク: PCからの受信確認を各ファイルの開始時1回にし、DKがSDログを自律回収する。
- 環境: Windows、認証付きBLE、nRF54L15 DK、OpenOCD CMSIS-DAP/TCP、STM32F446RE。
- 既存の通常経路は同時に1命令しか実行できず、OpenOCDが唯一のDAP要求元だった。
- 実機試験でOpenOCD起動後の能力照会を追加し、この所有者の契約を破った。

## 結果・エラー

`BleProbe._clear_reply()`で`AttributeError: 'NoneType' object has no attribute 'done'`。中継側で接続を閉じ、OpenOCDの後続メモリ操作も失敗した。最初の測定は中断して失敗扱いとし、性能比較へ含めない。次セッションで検証用RAMの要求・状態・エラーが0であり、SD検証ファイルの作成が始まっていなかったことを確認した。不明な命令は再送していない。

## 原因

`BleProbe.exchange()`は同じインスタンスの`reply`を単一の進行中命令として使う。Tclの要求元とは別に呼んだ能力照会が、このFutureを共有してしまった。BLEやSDのデータ欠落の問題とは区別する。

## 解決・回避策

1. 能力照会・PHY/接続設定をOpenOCD起動前に済ませる。
2. OpenOCDの`poll off`が完了した後で、DKへ自律転送の所有権を渡す。
3. 自律転送の開始受信確認は専用のWrite Without Responseで1回送る。通常exchangeを使わない。
4. `exchange`に進行中Future/自律所有者のガードを追加し、競合は既存のFutureを変更する前に拒否する。
5. 中継停止をPC受信側へ伝え、受信待機だけが残ることを防ぐ。
6. DKの解放済みEND通知前には通常DAPを再開しない。中断時は所有接続を閉じて解放し、タイムアウトした命令は再送しない。

## 検証・状態

ホスト回帰テストで、進行中Futureが上書き/キャンセルされないこと、自律転送中の通常DAP拒否、中継停止の伝播を確認。静止実機の3,000,000 B転送は73.781秒、全バイトとSHA-256、ファイルCRC、SD原本前後のCRCが一致。転送所有権移譲後のPC送信はBEGINとSTART受信確認の2件だけ。既存のSWD、STM32全量書込み・照合も成功した。この競合の修正はresolved。無線距離・混雑と実走行終了経路は未測定。

## 関連

- `D:/robotrace/STLink_bluetooth/.cache/start-confirm-before/transfer-1.log`（失敗）
- `D:/robotrace/STLink_bluetooth/.cache/start-confirm-transfer-2/result.json`（成功）
- `D:/robotrace/STLink_bluetooth/tests/test_log_push.py`
- [書込み・デバッグ手順](../../.agents/skills/robotrace-flash-debug/references/codex-stlink-cli-debug.md)
