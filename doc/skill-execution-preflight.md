# Skill実行前の共通確認

ロボトレース用Skill共通の実行手順。分野固有の条件は各Skillの参照、発生事実は`doc/失敗事例/`へ置く。同じ対策を各ファイルへ複製しない。

## パス・範囲・権限

1. リポジトリルート`D:\robotrace\robotrace_v2`と既存差分を確認する。ビルドのworkdirは`D:\robotrace\robotrace_v2\robotrace_v2`、解析・文書・ローカル検証はリポジトリルートを明示する。別リポジトリとの読取は絶対パス、Gitは`git -C <対象ルート>`を使う。
2. 関連する失敗事例を既存フォルダから検索し、最新追記まで読む。手順の読込結果を確認してから、依存する操作を組み立てる。
3. 必須パスは`Test-Path -LiteralPath`で確認し、Falseなら停止する。未知のファイルは実在する親へ`rg --files <親> -g '<分類>'`を使う。過去文書・成功記録のパスも現存を保証しない。rgのパス引数に`*`やBashのbrace展開を置かず、`-g`へ分離する。終了コード2以上は検索失敗として止める。
   一覧取得と、その結果に依存するファイルの読込みは別のツール呼出しに分ける。独立していない列挙と読込みを並列実行や同一バッチへ混ぜない。ワークスペース直下とリポジトリ直下の設定ファイルは、それぞれ実在を確認したパスだけを読む。
4. 現在のpermission profileを確認する。作業ツリーのwrite許可から`.git`・`.agents`・個人Skill・SDの許可を推測しない。承認済み作業でreadのみの対象へ書く場合は初回から対象を限定した`require_escalated`を使う。拒否を別ツール・ACL変更で迂回しない。
5. 出力先を絶対パスへ解決し、親を用意してから起動する。ファーム直下からリポジトリの`build/`へは`../build/`。リダイレクト失敗をビルド成功と扱わない。

検索例（対象ディレクトリの存在確認後に使用）:

```powershell
rg -n 'Interrupt1ms|wheelClick' 'D:\robotrace\robotrace_v2\robotrace_v2\Core\Src' -g '*.c'
```

## ランタイム・文字コード・編集

- Pythonは`Get-Command python.exe`と実体の存在で確定する。Store aliasなら利用可能な同梱ランタイムを調べる。必要モジュールはその実体の`importlib.util.find_spec`→importで確認する。同梱環境に依存があると仮定しない。
- Skill標準検証器にはPyYAMLが必要。不足時は構造・リンク・差分の代替検査を行い、標準検証器未実行と報告する。詳細は[PyYAML不足](失敗事例/2026-09-29-skill-validator-missing-pyyaml.md)。
- 現Windows環境ではARM/host GCC・生成exe・CubeCLTツールにDLL再配置エラーの履歴がある。該当ツールは初回から許可された制限外環境を使う。配布済みの`RlogToCsv.exe`を子プロセスで呼ぶPowerShell回帰も、親のテスト入口から同じ実行条件を使う。起動失敗をソース不良と解釈せず、環境が変わったら版表示等で確認する。
- 日本語テキストはUTF-8を明示し、BOM混在入力は`utf-8-sig`で読む。Python出力は`PYTHONIOENCODING=utf-8`、Matplotlibはimport前に書込可能な`MPLCONFIGDIR`を設定する。CLI出力は原バイトを保存し、保存規約/BOMを確認して表示用に復号する。
- 日本語を含むWindows PowerShell 5.1用ps1はUTF-8 BOMを維持し、変更後は実`powershell.exe -NoProfile -ExecutionPolicy Bypass -File`で確認する。DSHブリッジなどPowerShell 7用ps1も、署名ポリシーがある環境では`pwsh.exe -NoProfile -ExecutionPolicy Bypass -File`でプロセス限定の起動条件を使い、端末のポリシーは変更しない。`foreach`結果は配列へ保持してからパイプへ渡す。
- 複雑な複数行コードやHTMLを`python -c`・`node -e`へ埋め込まずスクリプトを使う。`$skill-name`等の保存は単一引用符でリテラルを保つ。
- 編集アンカーは直前に読んだ一意な完全行を使う。C識別子の置換は単語境界、関数抽出はプロトタイプと定義を区別する。文字化けコメントや関数を横断する貪欲な正規表現に依存しない。
- `apply_patch`の同一パスは1つの`Update File`にまとめる。全置換でも同じパッチにDelete/Addを重ねない。大幅改稿は別領域で更新案を検査し、変更前ハッシュ一致を確認して反映する。
- 追記生成では既存CRLFをdecodeしたままWindowsの自動改行変換へ渡さない。改行を一度正規化し、明示した改行のbytesで保存する。反映前後にCRCRLFがないことも検査する。
- 一括編集は全対象の存在・一意性・編集案を確認してから書く。失敗後は先行変更を読み戻し、未実行部分だけ再開する。コメント整理ではコード・マクロ継続・USER CODE境界が不変か確認する。

## 実行と証跡

- PowerShellは`$ErrorActionPreference='Stop'`に加えnativeコマンドの終了コードを確認する。生成→ビルド→書込み→GDBは逐次実行し、前段成功と新しい成果物を確認する。
- `exec_command`がsession_idを返したら、同じセッションの`write_stdin`で終了コードと最終出力まで回収する。待機呼出し・途中のPASS・PID生存だけで完了としない。所有session/PIDだけを停止する。
- ハッシュ照合は対象の名前・期待件数を先に検査し、空集合の全件一致を成功にしない。無変換コピーはbytesで保存し、改行変換を含むコピーと契約を分ける。
- 複数execで共有する一時成果物はworkspace内の明示した作業領域へ保存し、次段で存在・SHAを確認する。sandbox TEMPが共通とは仮定しない。
- 過去の固定列数・電圧・ゴール回数・ベンチAPIを現行仕様へ戻さない。現在のユーザー指定・AGENTS.md・実ソースと照合する。ホスト成功で未検証の実機原因をresolvedへ変えない。
- `helper_unknown_error: setup refresh had errors`ではシェルや並列数だけを変えて反復しない。許可された最小操作へ切り替え、部分成功を確認する。
- ツールの呼出し入口は宣言に従う。トップレベル専用ツールを推測で`functions.exec`内の`tools.*`へ送らない。

## Gitと文書検査

- `status/diff/log`は通常権限の読取。index/refs更新は現在の権限に従う。ロック作成のPermission deniedを残留lockと決めつけて削除しない。
- commit/pushは依頼された場合に行う。対象差分・branch・remote・既存stageを確認し、対象だけstageして`git diff --cached --check`と内容を確認する。「今後日本語で」を履歴amendの依頼へ変換しない。
- 除外ディレクトリ内の追跡済みファイルは`git ls-files`で追跡を確認し、対象限定の`git add -u -- <path>`を使う。通常addが非0でも先行ステージが残る場合があるため、失敗後はcached差分を確認して未完了分だけ処理する。生成物を含む広い`-f`追加はしない。[追跡済み解析文書の事例](失敗事例/2026-11-04-git-add-tracked-ignored-directory.md)
- `git diff --check`は未追跡を含まない。新規ファイルは`git diff --no-index --check -- NUL <file>`で確認する。終了0/1かつ空白診断なしを受理し、既存の改行正規化設定を変えて警告を隠さない。段階的コミットは隣接する全段階も検査する。
- Markdownリンク検査はコードフェンス内の例示を除外する。移動・統合・削除した文書の参照を更新し、既存の別作業の文書を検査都合で整形しない。
- 部分取り込みでは未導入機能の説明を節ごと持ち込まない。認証・ネットワーク・権限の失敗を区別し、workflow権限不足をsandbox昇格だけで解決しようとしない。
