---
type: codex-failure
date: 2026-11-04
task: 現在の文書・解析変更のコミット
status: resolved
severity: low
tags: [codex/failure, git, staging]
---

# 除外ディレクトリ内の追跡済み文書を含むgit addが非0終了

## 確認した事実

対象21ファイルを明示したgit addが、analysisは除外対象という診断を出し終了1となった。後続のコミット処理は停止したが、statusとcached差分では対象21ファイルすべてがステージされていた。非0終了をステージ全体の取消しと解釈できない。

`git ls-files --error-unmatch -- analysis/path_progress_14120_14128/report.md`は成功し、対象は追跡済みだった。`git check-ignore -v --no-index`で.gitignoreの`/analysis/`規則との一致を確認した。未追跡生成物は追加されていない。

## 原因・対処

追跡済みの解析文書と除外ディレクトリの組合せで通常addが診断を出した。Git内部で診断に至る詳細は未調査。権限拒否ではなく、昇格追加やignore設定変更は必要なかった。

成功済みステージを保持し、追跡確認後に対象限定の`git add -u -- analysis/path_progress_14120_14128/report.md`を実行した。終了0、`git diff --cached --check`成功と対象21件の保持を確認した。

## 再発防止・確認方法

- ステージ前に追跡状態と除外規則を確認し、既存の追跡済みファイルの更新・削除は対象限定のadd -uで扱う。未追跡の追加とは分ける。
- add失敗時はcached差分と作業差分を確認し、既に成功したファイルを取り消したり全体を盲目的に再実行したりしない。
- ステージ後に対象一覧・件数・cached空白検査を確認してからコミットする。除外された生成物を広いadd -fで追加しない。

手順は[共通事前確認](../skill-execution-preflight.md)へ反映。対象限定add -uの成功と部分成功の確認方法を検証したためresolved。
