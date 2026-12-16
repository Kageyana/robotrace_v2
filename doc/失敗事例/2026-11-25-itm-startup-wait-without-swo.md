---
type: codex-failure
date: 2026-11-25
task: "走行後3 MBログのBLE転送高速化"
status: open
severity: low
tags:
  - codex/failure
---

# SWO受信なしで残留ITM設定により起動処理が待つ

## 要約

STM32のFlash全量照合と`CORE_STATE=running`は成功したが、起動後のSD/IMU初期化フラグが両方0のままだった。出力0を確認して一時停止すると、`_write()`から呼ばれたCMSIS `ITM_SendChar()`のPORT0空き待ちにいた。FaultとPRIMASKは0だった。

## 発生した状況

- 対象はnRF54L15 DKからBLE/SWDで操作する静止中のSTM32F446RE。
- SWOを受信しないSDログ後送の試験。以前のトレース状態が残り、ITM TERは1だった。
- OpenOCDの診断には`timeout waiting for ITM_TCR_BUSY_BIT`もあった。

## 結果・原因

CMSIS実装は入口でITM有効とTERを確認した後、`while (ITM->PORT[0].u32 == 0)`ではTERを再確認しない。そのためTER/TCRを無効化するだけでは、既に入った待機を抜けなかった。最初にITMを有効化した操作と、トレース送信が進まなくなった詳細条件は未確定。

## 検証済みの回避策

SWOを使わない静止試験で、トレースレジスターとCPU状態を記録し、ITM TER/TCRを0にしてから`reset run`した。SD/IMU初期化成功、CPU実行中、開始要求なし、左右PWM=0、Faultなしへ復帰した。その後、同じ3 MBの実SD→BLE転送で全バイト・SHA-256・全CRC一致とSD原本前後のCRC一致を確認した。

回避は確認済み。残留設定の発生元とITM停止の根本条件は未特定なので、この記録全体はopenとする。通常アプリのITM出力実装は変更していない。

## 今後の予防策

- `running`だけで通常起動成功とせず、SD/IMU初期化、開始要求、PWM、Faultを確認する。
- 初期化が止まった場合は、SD/IMU故障と即断せず、出力0を確認してPC・PRIMASK・Fault・ITM設定を調べる。
- SWOを使わず、RAM保全を必要としない静止書込み試験に限って、ITM無効化後の再起動を回避経路として使う。SWO利用中には適用しない。走行後のRAM回収ではリセット前に証拠を保存する。

## 関連

- [書込み・デバッグの実行手順](../../.agents/skills/robotrace-flash-debug/references/codex-stlink-cli-debug.md)
- `D:/robotrace/STLink_bluetooth/.cache/log-ten-pc-inspect.log`
- `D:/robotrace/STLink_bluetooth/.cache/log-ten-raw-fast/result.json`（TER/TCR無効化のみでは未復帰）
- `D:/robotrace/STLink_bluetooth/.cache/log-ten-raw-fast-clean/result.json`（再起動後の成功）
