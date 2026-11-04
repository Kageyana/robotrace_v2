---
name: robotrace-hardware-review
description: robotrace_v2の機体、KiCad回路、CubeMX ioc、センサー配置、配線、電源、ピン割り当て、機体寸法を確認し、ハード変更のコード反映を点検するときに使う。
---

# 機体・回路確認

## 実行前

[共通事前確認](../../../doc/skill-execution-preflight.md)と[形状・軸・取得の注意点](references/failure-prevention.md)を読む。実機操作を伴う場合だけ書込み・デバッグSkillのST-Link手順へ進む。

## 参照資料

実在ファイルを列挙し、対象に応じて以下を照合する。

- 機体：`Machine/robotrace_v3.STEP`。現在の実機との一致は別途確認する。
- 回路：`Circuit/`の`robotrace_v2_main_v2`、`robotrace_v2_Linesensor`、`robotrace_v2_Sidemarker`、`robotrace_v2_Extended_UI`。PDFだけでなく必要な`.kicad_sch/.kicad_pcb`を読む。
- MCU：`robotrace_v2/robotrace_v2.ioc`、生成初期化コード、関連`.c/.h`。

変数名だけからピン・配線・電源・コネクタの意味を推測しない。コードの基準値と符号規約は[AGENTS.md](../../../AGENTS.md)を参照する。

## 確認手順

1. 設計版・実装版・実機の対応を確認し、抽出座標の出典と基準原点を記録する。
2. 対象の信号を回路→端子→`.ioc`→HAL初期化→アプリで追う。左右・極性・単位・ボードから機体への座標変換を確定する。
3. 変更の影響を以下から選び、関係する定義と読取/出力先を照合する。
4. `.ioc`変更時は再生成・Debug/Releaseビルド・GPIO機能競合を確認する。実測が必要な寸法や極性は未確認のまま区別する。

| 対象 | 主な確認項目 |
| --- | --- |
| ライン・マーカー | 個数/左右順、ADCチャネル、LED位相、DMA、校正、取得→公開→制御 |
| 駆動系 | 左右モーター、PWM、回転方向、エンコーダ方向/分解能、減速比、タイヤ・距離換算 |
| IMU | 実装方向、軸符号、SPI設定、電源・ODR/帯域/レンジ、位置補正 |
| 電源・電流 | 分圧・換算、センサー方向/有効性、校正、電源系統 |
| UI・SD | GPIO、表示/ボタン、SPI/CS/電源/カード検出 |
| 機械形状 | 外形、投影半幅、センサー位置、クリアランス、基板配置 |

コードへ反映した場合は関連定義、ログ列の意味、SD設定、AGENTS.mdを揃える。確認した資料と事実・推測、実機で必要な確認を報告する。
