---
status: resolved
task: STM32Cubeバンドル更新後のReleaseビルド失敗を修正
---

# バンドル更新後にGCC 15が型不一致と宣言漏れをエラーにした

2026-12-06、VS Codeのプロジェクト用バンドルをCMake `4.4.3+st.1`、Ninja `1.13.2+st.1`、GNU Tools for STM32 `15.3.1+st.1`に更新した。15:43の「CMakeビルド」ログでは構成・生成が成功し、GCC 15.3.1でのコンパイルが以下の箇所で停止した。同日15:17のGCC 13.3.1のビルドでは同じ診断が警告だった。[GCC 14からの診断変更](https://gcc.gnu.org/gcc-14/porting_to.html#c-language-issues)

- `control.c`のADC2と`WS2812C.c`のTIM1は16ビットDMAバッファを4バイト境界に配置し、HALの`uint32_t *`引数にアドレスを渡す。
- `sd_diskio_spi.c`と対応ヘッダーで、書き込みコールバックをFatFs指定の`const BYTE *`に揃える。
- `ssd1306.c`で`<stdio.h>`をインクルードし、`vsprintf`の宣言を取得する。

`build/Release`のキャッシュには旧NinjaとGCC 13の補助ツールも残っていた。旧ELF、map、キャッシュを退避し、`cube-cmake --fresh`で再構成した。分離したビルドディレクトリのDebugとRelease、および通常の`build/Release`で、Ninja `1.13.2+st.1`とGCC 15.3.1によるリンク成功を確認した。通常ReleaseのRAM使用量は114,936 B、Flash使用量は207,012 B。DebugとReleaseのmapで8 KiBのスタック予約と2つの16ビットDMAバッファの4バイト境界配置を確認した。実機での動作は未確認。

ツール更新後、構成に失敗した場合はキャッシュにある実行ファイルのパスを確認し、コンパイルに失敗した場合は最初のソース診断を確認する。バージョン更新後は`CMake: Delete Cache and Reconfigure`で補助ツールも再検出できる。[旧Ninjaパスを参照した事例](2026-12-06-vscode-f7-stale-ninja-cache.md)

`record-failures` Skillは利用可能な一覧とローカル検索で見つからず、リポジトリ指定先に直接記録した。

追確認では、ADC2の`analogVal2`は明示的なアラインメントを省いた現行Releaseでも`0x200063c4`に配置されたが、入力セクションの要求は2バイトだった。WS2812Cの`pwmData`は、キャストを残して`_Alignas(uint32_t)`だけ外した比較用Releaseでもリンクに成功した。マップ上のアドレスは指定ありで`0x20019b0c`、指定なしで`0x20019b0a`。後者は4バイト境界にない。キャストの型チェックと、リンク後の実アドレスを確認する必要がある。[Cのポインター変換規則](https://cmu-sei.github.io/secure-coding-standards/sei-cert-c-coding-standard/rules/expressions-exp/exp36-c/)

2026-12-06、DMAバッファの明示的なアラインメント指定を外した後、ユーザーが実機に書き込み、正常に走行したと報告した。
