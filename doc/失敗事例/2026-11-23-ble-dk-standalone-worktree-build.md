---
type: codex-failure
date: 2026-11-23
task: "独立worktreeでBLE DKファームをビルド"
status: resolved
severity: low
tags:
  - codex/failure
---

# LZMAの参照だけのためにNordicモジュール変数を設定して構成に失敗した

## 要約

独立worktreeには既存の`.tools/sdk-nrf-3.1.1`がないため、LZMAソースの場所を`ZEPHYR_NRF_MODULE_DIR`で渡した。この変数はZephyr側の構成にも使われ、正式なNordicモジュール初期化なしでpartition_managerが入り、`Unknown CMake command "ncs_file"`で失敗した。コンパイル・書込み前の構成失敗だった。

## 解決・予防

通常のstandaloneビルドと同じモジュール一覧を維持する。部分的なSDKソース参照に`ZEPHYR_NRF_MODULE_DIR`を流用しない。今回はworktreeの`.tools/sdk-nrf-3.1.1`から実在する元SDKへローカルjunctionを作り、既存CMakeの相対パスによるLZMA検出を使った。失敗時に残ったCMake変数は`-U ZEPHYR_NRF_MODULE_DIR`で除外してから構成を再実行した。SDK本体・ACLは変更していない。

## 検証・状態

独立worktreeの全402ステップと、元ワークスペースの通常`build-dk.ps1`が成功した。両者ともLZMAを有効にし、同じFlash/RAM使用量になった。元ワークスペースの成果物を保全してDKへ書込み、通常DAP・BLE自律ログ転送・STM32書込みと全量照合が成功した。構成方法の修正はresolved。SDK全体を正式なZephyrモジュールとして組み込む手順は検証していない。

## 関連

- `D:/robotrace/STLink_bluetooth/.cache/start-confirm-before/dk-build.log`（失敗）
- `D:/robotrace/STLink_bluetooth/.cache/start-confirm-before/dk-build-corrected.log`（worktree成功）
- `D:/robotrace/STLink_bluetooth/.cache/start-confirm-before/dk-build-applied.log`（通常構成成功）
