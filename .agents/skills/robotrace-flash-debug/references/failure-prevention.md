# ビルド・ホスト検証の注意点

パス・権限・非同期完了・文字コードは[共通事前確認](../../../../doc/skill-execution-preflight.md)、実機接続の注意点は[ST-Link手順](codex-stlink-cli-debug.md)に集約する。以下は該当する検証を作るときに読む。

## 入力と成果物の同一性

- 通常のbuild/Debug・ReleaseのELFは可変。完了直後に構成名・SHA付きコピーを保全し、manifestの対象を固定する。旧結果を新ビルドで上書きしない。ソース/時刻の一致と実Flash全ロード領域の一致は別に確認する。[可変ELF](../../../../doc/失敗事例/2026-10-27-mutable-elf-provenance.md)
- Releaseの型付き読取はcompile_commandsの実効-g/-OとELFのDWARFを確認する。型情報なしの通常ReleaseにDebugの配置を流用しない。別の型付きビルドなら命令列と実Flashの一致まで確認する。[実効フラグ](../../../../doc/失敗事例/2026-10-31-release-dwarf-effective-flags.md)
- ローカル検証の旧スナップショット/依存JSON/生成C/exeは全存在・SHAを先に確認する。無ければ旧新比較未実施として現行検査と区別する。新しいCLI変数を既存実行ループで上書きしない。[依存生成](../../../../doc/失敗事例/2026-10-28-derived-analysis-helper-dependency.md)
- ログ/設定変更のPC変換は[SD保存の検証](../../robotrace-sd-settings/references/failure-prevention.md)へ進む。データのLE/BEをRAM・コンテナ・レコードで個別に確認する。

## ホストハーネスの契約

- 旧fixtureのグローバル定義は現行externと型を照合してから再利用し、CMSISの読込を済ませてから割込みモックを定義する。生成関数だけの試験は必要な定義を一意抽出し、gc-sectionsで無関係なSD/HAL依存が消えると仮定しない。[メタデータ比較の再発](../../../../doc/失敗事例/2026-10-13-adc-host-fixture-contract.md#2026-11-04メタデータ比較で旧fixtureの型とcmsis読込順を継承)

- モードは実ヘッダのdefine/enumを調べる。型修飾、構造体版、DWTのマクロ形、ハンドルのアドレス取得、推移includeと外部参照を実ソースで照合する。未使用関数の依存がリンクから消えると仮定しない。禁止するハード/SD/delay APIは呼ばれたら失敗するモックにする。[ADC契約](../../../../doc/失敗事例/2026-10-13-adc-host-fixture-contract.md)
- 実装式を試験へ複製しない。抽出ならstatic/プロトタイプ/定義を区別し全件の一意性を検査する。型・初期化・呼出順・実行条件・リセットを合わせ、保持値と実write時のsnapshotを分ける。生成成功後にだけビルドする。
- assert内に入力読込・状態更新を置かない。NDEBUGでも検査と操作が残ることを確認し、O0/O2の全出力と異常入力拒否を照合する。短縮候補の合法な拒否も正常な結果であり、採用だけをassertしない。[assert無効化](../../../../doc/失敗事例/2026-11-01-shortcut-host-assert-disabled.md)
- 旧新比較は同じコンパイラ・最適化・保存精度条件で行う。最終float値を保存してから比較し、x87拡張精度と保存floatを混ぜない。定数を可変にした候補は既定値で凍結実装の全トレース一致を先に確認する。[保存精度](../../../../doc/失敗事例/2026-10-12-host-float-snapshot-comparison.md)
- ホストとARMの整数型・整数昇格の差を検査し、意味と範囲を確かめて符号を揃える。試験を通すために製品式や警告を緩めない。既存参照版のwarning例外は対象を限定して記録する。[型差](../../../../doc/失敗事例/2026-10-21-slip-v2-host-signed-bounds.md)
- warning比較は対象翻訳単位の被覆を先に検査する。nm/sizeは改行とB/KBを正規化して読み、正確なRAM端はELFのセクション配置から求める。集計だけの失敗なら完成済みELF・原ログ・SHAを照合して集計だけ再開する。[警告契約](../../../../doc/失敗事例/2026-10-16-self-describing-header-test-contract.md)・[メモリ単位](../../../../doc/失敗事例/2026-10-18-build-memory-unit-parser.md)
- 定数移動の命令同一性は実行セクションを比較する。再配置表のシンボル番号差だけで動作変更と判断しない。[再配置](../../../../doc/失敗事例/2026-10-25-object-relocation-comparison.md)

## 制御・UIを検証する場合

- 停止保持は速度0検出→目標0のPID継続→出力0→保存/次走の実経路を検査する。保持中にPID値を変えて出力APIへ反映されること、時間境界・tick周回・正常/緊急停止・次走リセットを確認する。現在の保持時間はcontrol.h参照。[単純待機との混同](../../../../doc/失敗事例/2026-10-27-stop-hold-output-vs-delay.md)
- 白線fixtureは校正有効・クロス外・明部の群・実センサー重心を確認する。法線補正、未照合加速保留、100ms信頼度回復、200ms再合流確認、100ms操舵混合を別条件で検査する。前後補正比較では既存EKFを両側で固定する。[共通制御](../../../../doc/失敗事例/2026-10-31-path-common-validation-contract.md)・[前後補正](../../../../doc/失敗事例/2026-11-03-path-progress-validation-preflight.md)
- UIでは無変更時の描画回数、値だけ更新、全8ページ、DMA開始から完了までの実参照範囲の不変性、DMA中の同期転送禁止、結果描画後の復帰、部分転送後の全画面範囲復元を確認する。文字列だけのモックで転送寿命を検証済みとしない。[転送寿命](../../../../doc/失敗事例/2026-11-02-analysis-display-transfer-lifetime.md)
- 校正・取得の変更は[ハード確認の取得試験](../../robotrace-hardware-review/references/failure-prevention.md)を参照する。ホストのAPI計数/時間、合成閉ループ、疎なCSV再生を実SD時間・最長ISR・物理追従の保証へ読み替えない。
