# CodexからのST-Link/GDB操作

AGENTS.mdの許可と静止条件を前提とする。ツール実体は`Get-Command STM32_Programmer_CLI.exe,ST-LINK_gdbserver.exe,arm-none-eabi-gdb.exe`等で確認する。CubeCLTの固定版・旧ベンチAPI・配置件数を流用しない。

## 接続方式を選ぶ

- 書込み・通常起動の確認：既知の接続失敗を避け、初回からSWD・Under Reset・100kHzを使う。
- 走行後RAM/保存失敗の回収：リセットなしattachを使う。再起動・Under Reset・再書込みの前に生RAM/Flashを保全し、全ロード領域と一致するELFでだけ型付き復号する。

両経路とも開始要求・autoStart・左右PWM/TIM2比較値・CPU例外/割り込み状態を確認する。異常なIPSR/PRIMASK/Faultをガード除外で通過しない。再起動後の正常値で過去の異常を否定しない。

## 書込み

1. GDBと所有サーバーを終了してST-Linkを解放する。プローブ列挙・電圧だけでMCU接続成功としない。STM32F446のDevice ID 0x421とCore IDを確認する。
2. 対象構成ELF・ソース/ビルド情報・SHAを確認して書込む。下記はDebug例。実体パスは発見済みのものへ置き換える。

```powershell
STM32_Programmer_CLI.exe -c port=SWD mode=UR reset=HWrst freq=100 -d "D:\robotrace\robotrace_v2\robotrace_v2\build\Debug\robotrace_v2.elf" -v -rst -s
```

3. CLIの完了・照合・起動の結果を回収する。100kHzの書込み＋照合は60秒を超え得るため短い全体timeoutで切らない。待機はsessionで分割し、包装処理のtimeoutには全体の余裕を持たせる。
4. USBエラーや中断後はダウンロード未開始/開始済み/照合済みを区別する。開始後の像はunknownとして保持し、接続復旧とFlash読戻しで確定してから次へ進む。盲目的に同一書込みを反復しない。

Device IDが取得できなければ書込みへ進まず、所有プロセス・電源・SWDIO/SWCLK/GND/NRSTを確認する。[接続中断](../../../../doc/失敗事例/2026-10-27-stlink-usb-during-flash.md)

## GDB

1. Programmer CLIの完了・終了を確認する。サーバーはSWDの`-d`、ポート`-p`、Programmerのbinを指す`-cp`を毎回指定し、PIDとstdout/stderrを保持する。背景起動は`Start-Process -WindowStyle Hidden`を使う。

```powershell
ST-LINK_gdbserver.exe -d -g -e -p 61234 -cp "C:\ST\STM32CubeCLT_1.19.0\STM32CubeProgrammer\bin"
```

上記パスは例で、発見した実体へ置き換える。生存と待受確認後、一致ELFを読み込んだGDBを接続する。サーバーとCLIで同時接続しない。

2. 現CubeCLT ARM GDBはPython非対応。生成.gdb内のpython/pi/python-interactiveを実機接続前に拒否し、集計は外部Python/PowerShellで行う。別版へ替えたらshow configurationで確認する。
3. GDBの直接`call`は使わない。非ブロッキング関数でも例外状態が崩れた履歴がある。センサーON/OFF・FatFs・校正は通常UI/メイン経路を通す。古いUI変数は周期上書きを確認し、注入値が残ると仮定しない。[直接call](../../../../doc/失敗事例/2026-10-28-gdb-call-exception-state.md)
4. 対応不明の`monitor reset halt`を使わない。通常起動を調べる場合はmonitor helpで対応を確認する。RAM回収ではリセットしない。
5. ブレークは実ELFに存在する関数シンボルを使い、必要な一点だけ一時設定する。大量ヒットする条件付きブレーク、モーター回転中のコア停止を避ける。型/enum幅/シンボル存在は対象ELFで確認する。
6. compare-sectionsのMIS-MATCHEDだけでFlash異常と断定しない。読取可能ならdumpとELFロード領域の全バイトを比較する。原CLIログはバイト保存し、証跡復号の失敗だけで実Flashを再書込みしない。

## 終了と復旧

- Ctrl+C無応答では入力を重ねず、自分のGDB/サーバーだけを終了する。RAM回収中なら機体電源を保ち、ST-Link側USB復旧後もリセットなしで再確認する。
- 通常復旧でリセット・停止が必要な場合だけ、ST-Link解放後に次を使う。

```powershell
STM32_Programmer_CLI.exe -c port=SWD mode=UR reset=HWrst freq=100 -rst -halt
```

- Device ID・Core halted、出力0・開始要求なしを確認する。試験で変更した割込みマスク・DBGMCU凍結・負荷・センサー状態は保存値へ復元し、detachと所有サーバー終了まで確認する。
- IWDG/HardFault/SD保存異常では故障レジスタ・リセット要因・RAMを保全する。停止中タイマーの進行とデバッガ自身の観測影響を通常走行統計から分ける。
