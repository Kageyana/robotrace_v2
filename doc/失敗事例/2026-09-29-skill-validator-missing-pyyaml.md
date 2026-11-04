---
type: codex-failure
date: 2026-09-29
task: Skill標準検証器の依存確認
status: open
severity: low
tags: [codex/failure, skill, python/dependency, validation]
---

# PyYAML不足でSkill標準検証器を実行できない

## 確認した事実

`skill-creator`の`quick_validate.py`は`yaml`をimportする。依存不足はSkill内容の不正を意味しない。

| 発生日 | 対象・結果 |
| --- | --- |
| 2026-08-11 | 個人Skill record-failures作成時、`ModuleNotFoundError: No module named 'yaml'`。追加導入せずfrontmatter・必須ファイル・参照を手動確認。旧記録のresolvedは代替確認の完了を示していた |
| 2026-09-29 | ST-LinkデバッグSkill改修時、通常Python 3.10とCodex同梱Pythonの両方で同じ依存不足。標準検証は保留し、必須キー・参照・フェンス・空白を代替検査 |
| 2026-11-04 | AGENTS/5Skill整理時、実Python310のfind_specでyaml不在を事前確認。標準検証器は起動せず、構造・リンク・実ソースとの整合・差分を検査 |

## 原因・対処

対象PythonにPyYAMLがない。Skill整理だけのために依存を自動導入せず、利用可能な環境を確認する。代替検査の成功と標準検証器の成功を区別する。

## 再発防止・確認方法

検証器起動前にそのPython実体で`importlib.util.find_spec('yaml')`を確認し、存在する場合だけimport→標準検証へ進む。不在ならfrontmatter必須キー、フェンス、本文リンク、差分の空白を確認し、標準検証未実行と報告する。この入口を[共通事前確認](../skill-execution-preflight.md)へ集約する。

PyYAMLを備えた環境で標準検証器の成功を確認するまではopen。2026-08-11の重複記録は上表へ統合した。
