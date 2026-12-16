# VS CodeのBuild + FlashをBLEで使用する

対象のワークスペースは `D:\robotrace\robotrace_v2\robotrace_v2`。STM32CubeIDE for Visual Studio CodeとCMakeの既存のビルド設定を使用します。

## 通常の操作

1. VS Codeで従来どおりビルドプリセットと書き込み対象を選択します。
2. nRF54L15 DKと機体へ給電し、DKと機体のSWD/GND/NRSTを接続します。BLE書き込み時は有線ST-Linkを機体のJ13から外します。DKのUSBは電源用として接続したまま使用できます。
3. SWOやデバッグ用に `bridge.py` とOpenOCDを起動している場合は、そのセッションを終了します。
4. **タスクの実行 → Build + Flash** を実行します。

既存の `CMake: clean rebuild` が選択中のビルドプリセットで完了したあと、`BLE: Flash project (SWD)` が `${command:cmake.launchTargetPath}` のELFをBLE経由で書き込みます。ビルドに失敗した場合は書き込みへ進みません。

BLE用のPythonスクリプトは中継とOpenOCDを自動起動し、デバイスIDの確認、必要なセクターの消去、全ELFデータの転送、読み戻し照合、再起動を行います。別に `bridge.py` を起動する必要はありません。

`verified ... bytes` と `CORE_STATE=running` が出力され、タスクが終了コード0で完了したことを確認してください。接続や書き込みの失敗はタスクのエラーとして返します。通信中にタイムアウトした命令は自動再送しません。

## 使用する環境

- BLEプローブのチェックアウト: `D:\robotrace\STLink_bluetooth`
- Python: PATH 上の `python`（Python 3.14）
- OpenOCD: BLE書き込みとログ受信はユーザー環境変数 `PATH` から検索します。F5デバッグの `serverCwd` は `C:/tools/openocd/bin` を指定しています。別の場所にインストールした場合は `.vscode/launch.json` の `serverCwd` を更新してください。
- 書き込みスクリプト: 同ディレクトリの `flash-full.py`（既定のストリーム実行）
- 接続先: スクリプトに設定されているこの機体の既定DK。別のDKへ自動で切り替わりません。

タスクでは、現在のワークスペースから `../../STLink_bluetooth` を参照します。フォルダー構成を変更した場合は `.vscode/tasks.json` のBLEタスク内のPythonとスクリプトのパスを変更してください。`type: process` を使用し、ELFパスを独立した引数で渡すため、空白を含むパスもシェルの引用符に依存しません。

BLE環境の準備・DKのファームウェア・Windowsのペアリングは [BLEプローブのREADME](../../STLink_bluetooth/README.md) を参照してください。SWO用の `--swo-fast` は書き込みタスクには不要です。

## タスクの使い分け

| タスク | 実行内容 |
|---|---|
| Build + Flash | 選択中の構成をクリーンビルドし、BLEで書き込み |
| BLE: Flash project (SWD) | 選択中の既存ELFをBLEで書き込み。ビルドは実行しない |
| Build + Flash (ST-Link) | 従来のクリーンビルドと有線ST-Linkでの書き込み |
| CubeProg: Flash project (SWD) | 従来のSTM32CubeProgrammerによる有線書き込み |

F5の `Build & Debug Microcontroller - ST-Link` / `Attach to Microcontroller - ST-Link` は既存のST-Linkデバッグ設定です。BLE経由では次の設定を選びます。

## 確認した範囲

タスクのJSON、依存先、既存ビルド・有線タスクの維持、Python/スクリプトの実在とCLI起動を確認しています。Build + Flashの進捗表示と、F5からのBLEデバッグ起動はユーザーが実機で確認済みです。

## BLE経由のソースデバッグ

1. CMakeのビルドプリセットを **Debug** にし、書き込み・デバッグする対象を選びます。
2. 実行とデバッグ（Ctrl+Shift+D）の一覧で **STM32Cube: Build & Debug via BLE** を選び、F5を押します。
3. クリーンビルド、進捗付きBLE書き込み・全量照合・再起動、デバッグ用BLE中継の接続を順に実行します。その後OpenOCDとGDBが起動し、リセット後の `main` で停止します。
4. ブレークポイント、続行、一時停止、ステップ実行、停止中の変数・ウォッチ・レジスター・メモリー参照を使用します。
5. デバッグを停止すると拡張機能が所有するOpenOCDを終了し、そのTCP接続が閉じるとBLE中継も終了します。起動途中のエラーで中継だけが残った場合は、タスクの終了から **BLE: Start debug bridge** を終了してください。

ST製の **STM32Cube Debug Generic GDB Server**（`stgdbtarget`）を使用します。このPCにはインストール済みです。書き込みとGDBは同じ `${command:cmake.launchTargetPath}` のELFを使い、GDBからの二重ダウンロードを行わずシンボルを読み込みます。デバッグの前処理が失敗した場合は、VS Codeの「問題を無視して続行」を選ばず、エラーを解消してからやり直してください。

デバッグ中は機体を静止させ、有線ST-LinkはJ13から外します。別のBLE書き込みやSWO中継と同時には起動しません。今回の設定は通常の停止・ステップデバッグ用です。別GDB接続を使うLive WatchとRTOSプロキシは無効にしています。BLEでは変数の大量表示やメモリー更新に待ち時間が出るため、必要な項目に絞ってください。再起動操作はOpenOCDの `reset halt` 後に `main` まで実行します。

起動設定はインストール済み拡張のスキーマ、タスク依存関係、待受検出、ツールのパスを検査しています。F5による実機デバッグの開始はユーザー確認済みです。ブレークポイント停止・ステップ実行の個別確認は未実施です。

参考: [ST公式の外部ツール連携](https://dev.st.com/stm32cube-docs/stm32cubeide-vscode/latest/en/docs/markup/development/integration_with_external_tools.html)、[STM32Cube Debug Generic GDB Server](https://marketplace.visualstudio.com/items?itemName=stmicroelectronics.stm32cube-ide-debug-generic-gdbserver)。
