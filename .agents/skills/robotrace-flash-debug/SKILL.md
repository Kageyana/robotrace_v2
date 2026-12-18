---
name: robotrace-flash-debug
description: robotrace_v2をSTM32CubeCLT、STM32_Programmer_CLI、ST-Link/GDBでビルド・書き込み・デバッグするときに使う。接続確認、静止デバッグ、停止・復旧も扱う。
---

# 書込み・ST-Linkデバッグ

## 実行前

[AGENTS.md](../../../AGENTS.md)の許可・安全条件と[共通事前確認](../../../doc/skill-execution-preflight.md)を読む。ビルド/ホスト検証では[検証の注意点](references/failure-prevention.md)、実機接続では[ST-Link操作手順](references/codex-stlink-cli-debug.md)を先に読む。

書込みは機体とST-Linkの接続時だけ実行する。デバッグ中は実走行しない。静止回転試験は機体固定・車輪浮かせで行う。通常書込み後の空転は必須ではない。

## ビルド

明示workdirは`D:\robotrace\robotrace_v2\robotrace_v2`。コマンドと通常ログ2構成は[AGENTS.mdのビルド手順](../../../AGENTS.md#4-実装ビルド割り込み)に従う。

- 書込むELFとデバッグ用ELFの構成を合わせる。走行後RAMの読取は再ビルドせず、実Flashと一致する保存ELFを使う。
- 新規warningは変更前の対象翻訳単位を含む全体ログと比較する。増分ログだけで既存/新規を判定しない。
- ELF、map、原ログ、ソースSHA、実効compile flagsを確認する。メモリ変更では8KiBスタック予約とRAM配置を両構成で調べ、実機最大使用量とは分ける。

## 実機操作

1. 書込みかリセットなしRAM回収かを選ぶ。保存失敗の調査では再起動・書込み前にRAM/Flashを保全する。
2. ツール実体、対象MCU、対象ELF、サーバー所有状況を確認し、ST-Link操作手順の該当経路で接続する。CLIとGDBサーバーを同時に使わない。
3. 書込み・照合・起動の最終結果を回収する。接続不能やUSBエラー時は同条件で反復せず、実行段階とFlash状態を確定する。
4. 起動後のIMU/SD/校正、開始要求なし、出力0を確認する。高速走行前の電圧チェックはAGENTS.mdに従う。

## 変更に応じた確認

ローカル検証はリポジトリルートから実行する。現在の`validation/`一覧と各runnerの入力/CLIを読んで選ぶ。過去文書の不在runnerや旧ベンチAPIを作業の前提にしない。

| 対象 | 利用可能な入口（実行前に再確認） |
| --- | --- |
| ログ保存・型付き読込 | `validation/log_storage/run.py` |
| センサー・割り込み | `validation/line_sensor_adc/run.py`、`validation/isr_diagnostics/run.py` |
| UI・解析表示 | `validation/shortcut_ui/run.py`、`validation/analysis_display/run.py` |
| 経路・白線・FF | `validation/path_curvature/run.py`、`path_fusion/run.py`、`path_heading_fusion/run.py`、`path_observation/run.py`、`path_yaw_ff/run.py`（すべて`validation/`配下） |
| 未照合・延長・完全逸脱 | `validation/path_unmatched_speed/run.py`、`path_white_extension/run.py`、`emergency_line_loss/run.py`（同上） |
| 停止保持・短縮探索 | `validation/goal_stop_ramp/run.py`（ゴール後停止、LLVM clangでCRTなし実行）、`validation/stop_motor_hold/run.py`（旧2000ms仕様のまま未更新）、`validation/shortcut_speed/run.py` |

表は試験の成功や現行全機能の被覆を保証しない。最新の進捗補正・ゲイン別設定等の専用runnerは、このチェックアウトにない場合がある。無い試験は未確認として報告する。

終了時は書込像・照合・通常起動の結果、実施した検証と残る実機確認を報告する。ホスト成功を実走行の成功へ読み替えない。
