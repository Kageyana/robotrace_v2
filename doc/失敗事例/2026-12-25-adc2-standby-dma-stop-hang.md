---
type: codex-failure
date: 2026-12-25
task: "マーカー間停止の確認走行"
status: open
severity: medium
tags:
  - codex/failure
  - firmware
---

# 起動直後のADC2切り替えでDMAが止まらず、発進前に固まる

## 要約

電源投入から2.2秒後、待機用の取得方式へADC2を切り替える処理が失敗し、`Error_Handler`で停止した。PCの指示が処理されず、走行は始まらなかった。モーター出力は0で、走行中には起こらない。

## 発生した状況

- タスク: BLE自動走行の確認走行（1走）
- 実行環境: Release（SHA-256 `7971cf1f5cf1…`）、電池8.06V
- 前提条件: 電源を入れ直した直後。2026-12-24以降の自動走行プログラムの起動11回で、この症状は初めて

## 何を試したか

1. PCからの指示は書き込めたが、`ack`が5秒間変わらず「機体が指示に応答しません」で終了した。
2. CPUを止めずに読み出した。`uwTick`は2214msのまま進まず、PCは`Error_Handler`内だった。
3. スタックの戻り先から、呼び出し元は`loopSystem`→`setADC2Standby`と分かった。

## 結果・エラー

```
hdma_adc2: State=TIMEOUT(3) ErrorCode=0x20(HAL_DMA_ERROR_TIMEOUT)
DMA2_Stream2: CR=0x02012d01（EN=1のまま、割り込み許可は消去済み） NDTR=1
ADC2: SR=0x32（OVR・STRT・EOC） CR2=0x703（ADON=1、CONT=1、DMA=1）
adc2StandbyActive=0 adc2StandbyUnavailable=0
RCC_CSR=0x0e000000（電源投入。IWDGやソフトリセットではない）
```

## 原因

- 事実: 待機方式への切り替え中に`HAL_DMA_Abort`が時間切れになった。戻し処理の`restartADC2(false)`も、DMAの状態が`TIMEOUT`のままなので開始できず、`Error_Handler`へ進んだ。
- 推測: `HAL_ADC_Stop_DMA`はADC2を先に止めてからDMAを止める。変換完了とADCの停止が重なると、DMAの転送が終わらず`EN`が残ると考えられる。再現はしていない。
- 切り替え処理は`ed760e2`（2026-11-08）で追加されたもので、ゴール停止の変更とは別である。

## 解決・回避策

- 回避: 電源を入れ直す。次の起動では正常に発進し、14459を完走した。
- 未修正。DMAのストリームを先に止めて`EN`が0になるのを待ち、その後でADC2を止める順にする。時間切れ時はDMAを初期化し直して、連続取得へ戻せるようにする。

## 今後の予防策

- 切り替えに失敗しても`Error_Handler`で固まらず、連続取得のまま待機できることをPC上の検査で確かめる。
- 「機体が指示に応答しません」が出たら、電源を切る前に`uwTick`とPCを読み、メインループが動いているかを先に見る。

## 関連

- 関連ノート: [ゴール停止の経緯](./2026-12-19-goal-stop-step-brake-spin.md)
- 参考リンク: `Core/Src/control.c`の`restartADC2`、`setADC2Standby`
