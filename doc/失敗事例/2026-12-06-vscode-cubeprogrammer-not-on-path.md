---
status: resolved
task: VS Code の有線書き込みタスクで STM32CubeProgrammer CLI の起動を修正
---

# VS Code の有線書き込みタスクが STM32CubeProgrammer CLI を起動できなかった

`CubeProg: Flash project (SWD)` と接続一覧タスクは `STM32_Programmer_CLI` をコマンド名だけで呼び出していた。`cmd.exe /d /c where STM32_Programmer_CLI` では見つからなかったが、STM32CubeCLT 1.23.0 の `STM32CubeProgrammer/bin` に実行ファイルがあった。

Windows のユーザー環境変数 `PATH` に `C:\ST\STM32CubeCLT_1.23.0\STM32CubeProgrammer\bin` を追加した。[タスク設定](../../robotrace_v2/.vscode/tasks.json)では `STM32_Programmer_CLI` をコマンド名で呼び出し、CLI が受け付けない BLE 用の `--address` 引数を有線タスクから削除した。変更後は VS Code を完全に終了して開き直す。CubeCLT のインストール先が変わった場合は、ユーザー `PATH` の該当項目を更新する。

更新後の Windows の環境変数を読み直した `cmd.exe` で、`where` が意図した実行ファイルを返すことを確認した。一覧用タスクと同じ `STM32_Programmer_CLI --list` は終了コード 0 を返し、ST-Link を 1 台検出した。実機への書き込みは未確認。
