---
type: codex-failure
date: 2026-08-23
task: シェル・パッチ実行ヘルパーの起動
status: open
severity: medium
tags: [codex/failure, tools, sandbox]
---

# exec/apply_patch helperのsetup refreshエラー

## 確認した事実

通常権限のプロセス起動/パッチで次のエラーが出た。ソースのビルド診断とは別の実行環境障害。

```text
helper_unknown_error: setup refresh had errors
```

| 発生日 | 対象・結果 |
| --- | --- |
| 2026-08-22 | ST-Link/開発環境確認でPowerShellとcmdの起動が失敗。require_escalatedの最小読取とSTM32ツール確認は成功し、Programmer CLIの接続を確認 |
| 2026-08-23 | ショートカット実装で並列読取だけでなく単発exec_command・apply_patchでも再発。昇格した逐次execは成功。一時コピーのunified diffをgit apply --check後に適用し、対象を確認して一時ファイルを削除 |

## 原因・対処

helper初期化の詳細原因は未確定で、並列実行だけが原因ではない。許可された必要最小限の操作へ切り替えることで作業を継続できたが、根本修復は確認していない。

## 再発防止・確認方法

- 同条件の通常実行をシェルや並列数だけ変えて反復しない。部分成功と未実行範囲を差分で確定する。
- 権限に従い最小操作を選ぶ。権限拒否を別ツールで迂回せず、編集案は対象限定の差分・適用前検査・適用後diffで確認する。
- 通常の実行ヘルパーの復旧を確認するまではopen。昇格実行の成功だけでresolvedとしない。

共通手順は[共通事前確認](../skill-execution-preflight.md)に集約する。2026-08-22の重複記録は上表へ統合した。
