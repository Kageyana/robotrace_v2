---
type: codex-failure
date: 2026-11-25
task: "走行後3 MBログのBLE転送高速化"
status: resolved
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

CMSIS実装は入口でITM有効とTERを確認した後、`while (ITM->PORT[0].u32 == 0)`ではTERを再確認しない。そのためTER/TCRを無効化するだけでは、既に入った待機を抜けなかった。

## 検証済みの回避策

SWOを使わない静止試験で、トレースレジスターとCPU状態を記録し、ITM TER/TCRを0にしてから`reset run`した。SD/IMU初期化成功、CPU実行中、開始要求なし、左右PWM=0、Faultなしへ復帰した。その後、同じ3 MBの実SD→BLE転送で全バイト・SHA-256・全CRC一致とSD原本前後のCRC一致を確認した。

この時点では通常アプリのITM出力を変更せず、送信が進まなくなる原因は未確認だった。

## 2026-12-23に走行後のソフトウェアリセットで再現した

通常終了と緊急停止に共通するリセット待ちでセンターボタンを押すと、RGB LEDが消えても初期化結果の表示が残り、操作できなくなるとの報告を受けた。HY0020からBLE/SWDで実機のFlashを読み出し、前回書き込んだRelease版の全221,008バイトと一致することを確認した。

機体を静止させ、発進要求と左右PWMが0であることを確認してから、デバッガーで `patternTrace=103`、続いて `swValTact=SW_PUSH` を設定した。1回目は `Ready?` に戻り、2回目は8秒以上経過しても `softreset=1`、`patternTrace=103` のままだった。画面バッファにはSDとIMUの初期化成功が表示され、HALの時刻は進んでいた。

停止時のPCは `0x08008cc0` で、旧版の `_write()` 内のITMポート0の空き待ちと一致した。TCRは `0x810009`、TERは1、PORT0は0、PRIMASK・CFSR・HFSRは0だった。`initSystem()` のLED消灯後にある `printf("hello \n")` から戻れず、発進待ちに切り替わらなかった。

`control.c` からこの出力を削除した。`main.c` の `_write()` では1文字につき最大16,384回まで空きを確認し、空きがなければその呼び出しの未送信分を破棄する。SDへの保存とBLEによるbin転送にはこの文字出力を使わない。

修正版のRelease版をBLEで書き込み、全221,016バイトの照合と再起動を確認した。OpenOCD接続時に `timeout waiting for ITM_TCR_BUSY_BIT` が記録されたが、以下の両条件でリセット後に発進待ちへ戻った。

- 再接続時の状態（TCR=`0x810008`、ITM無効）で10回中10回
- 旧版の停止時と同じ状態（TCR=`0x810009`、TER=1、PORT0=0）で10回中10回

全20回で画面バッファの `Ready?` の1,188画素がフォントと一致した。試験後にTCRを元に戻し、発進要求と左右PWMが0、SD・IMU初期化成功、Faultなしを確認した。走行と物理ボタンの押下は試していない。PCでは実装から抽出した `_write()` で送信途中の停止と次回の出力復帰を確認した。実機の記録はローカルの `build/softreset-itm-20261223/` にある `baseline.ocd`、`fixed.ocd`、`busy.ocd` を参照する。

## 2026-12-23にITMが送信できなくなる条件を確認した

ログ受信用の `receive-logs.py` では、BLE接続後に `robotrace-swd.cfg` を使ってOpenOCDが起動される。実機で使ったOpenOCD（`0.12.0+dev-g6fbe9e7`）の接続ログには、Cortex-M4の認識中に `ITM_TCR=0x10009`、`ITM_TER=1` が書き込まれた記録がある。これはOpenOCDの[接続時の処理](https://github.com/openocd-org/openocd/blob/master/src/target/cortex_m.c)と[ポート0の既定値](https://github.com/openocd-org/openocd/blob/master/src/target/armv7m.c)に一致する。

通常のSWD接続ではSWO出力を使わず、`DBGMCU_CR=0x07` のままなので、トレース出力回路（TPIU）にクロックが供給されない。[STM32F446のリファレンスマニュアル RM0390](https://www.st.com/resource/en/reference_manual/dm00135183-stm32f446xx-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf#page=1304)によると、`TRACE_IOEN` を1にするとTPIUにHCLKが供給される。ITMだけが有効な状態で文字が蓄積すると、空きが戻らず、再接続時にもOpenOCDのBUSY解除待ちがタイムアウトする。

HY0020とのBLE接続を保ち、発進待ちで左右PWMが0であることを確認してから、デバッガーでITMポート0に1バイトずつ書き込んだ。以下の結果を2回確認した。

| DBGMCU_CR | 実測結果 |
| --- | --- |
| `0x07`（TRACE_IOEN=0） | 11バイト書き込んだ後に空きがなくなり、200ms後もTCR=`0x810009`、PORT0=0だった。 |
| `0x27`（TRACE_IOEN=1） | ビット5だけを変更すると、100ms後の確認でTCR=`0x10009`、PORT0=1に戻った。続けて20バイト書き込んでも空きがあった。 |

11バイトはこの条件での実測値で、固定の容量を示す値ではない。試験後に設定を戻し、通常のログ受信待ちに復帰した。SWOの外部受信は試していない。旧版の初期化停止は対策済みで、今回の調査では接続設定とファームウェアを変更していない。測定記録は `build/softreset-itm-20261223/traceA.ocd`、再接続時の書き込み記録は同じフォルダーの `traceB.ocd` にある。

## SWO無効時の文字出力を省略した

`_write()` の入口で `DBGMCU_CR.TRACE_IOEN=0` なら、ITMにアクセスせず要求されたバイト数を返すようにした。SWO有効時も送信待ちの上限を維持した。

HY0020経由でRelease版の全221,032バイトを書き込み、照合した。再起動時にデバッガーで確認すると、22バイトの出力要求で `DBGMCU_CR=0x07` が読み取られ、ITMの送信処理に入らずに戻った。静止中にリセット待ちとセンター入力を模擬した10回すべてで、ITMポート0に空きがあり、画面バッファの `Ready?` がフォントと一致した。実機の記録は `build/softreset-itm-20261223/swoRun.ocd` にある。SWO有効時の送信と待ちの打ち切りはPCでレジスターを模擬して確認した。

## 今後の予防策

- `running`だけで通常起動成功とせず、SD/IMU初期化、開始要求、PWM、Faultを確認する。
- 初期化が止まった場合は、SD/IMU故障と即断せず、出力0を確認してPC・PRIMASK・Fault・ITM設定を調べる。
- STM32F446でSWO出力の可否を判定するときは、ITMの有効ビットに加えて `DBGMCU_CR.TRACE_IOEN` を確認する。DWTの時間計測でも使う `DEMCR.TRCENA` は維持する。
- SWOを使わず、RAM保全を必要としない静止書込み試験に限って、ITM無効化後の再起動を回避経路として使う。SWO利用中には適用しない。走行後のRAM回収ではリセット前に証拠を保存する。

## 関連

- [書込み・デバッグの実行手順](../../.agents/skills/robotrace-flash-debug/references/codex-stlink-cli-debug.md)
- `D:/robotrace/STLink_bluetooth/.cache/log-ten-pc-inspect.log`
- `D:/robotrace/STLink_bluetooth/.cache/log-ten-raw-fast/result.json`（TER/TCR無効化のみでは未復帰）
- `D:/robotrace/STLink_bluetooth/.cache/log-ten-raw-fast-clean/result.json`（再起動後の成功）
