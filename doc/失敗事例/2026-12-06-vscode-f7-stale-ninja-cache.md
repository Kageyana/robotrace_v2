---
status: resolved
task: STM32CubeIDE for Visual Studio Code のF7によるReleaseビルド失敗を調査
---

# F7でReleaseのCMakeキャッシュが旧Ninjaを参照した

2026-12-06、`D:\robotrace\robotrace_v2\robotrace_v2`を開いたVS CodeのF7で、`cube-cmake`が構成中に終了コード1を返した。VS Codeの「CMakeビルド」ログでは、`CMakeLists.txt:28 (project)`で`C:/ST/STM32CubeCLT_1.19.0/Ninja/bin/ninja.exe --version`を実行できず、`no such file or directory`で停止した。

`build/Release/CMakeCache.txt`の`CMAKE_MAKE_PROGRAM`にこの絶対パスが残っていた。旧パスは存在せず、現行のSTM32CubeCLT 1.23.0にはNinja 1.13.2が存在する。拡張のログにはCMake・Ninja・GNU Tools for STM32のプロジェクト登録解除もあり、調査時点で`.settings/bundles.store.json`と`.settings/bundles-lock.store.json`は空のオブジェクトだった。

確認では、別のビルドディレクトリにSTM32CubeCLT 1.23.0でReleaseを新規構成し、CMakeの構成・生成に成功した。続くビルドではGCC 14.3.1が`Core/Src/control.c:237`で`HAL_ADC_Start_DMA()`の第2引数の型不一致（実引数`uint16_t *`、関数の宣言は`uint32_t *`）をエラーにした。元のF7の停止はCMake構成段階で発生している。

復旧手順は、拡張のプロジェクト用バンドルを以前のCMake `4.0.1+st.3`、Ninja `1.13.1+st.1`、GNU Tools for STM32 `13.3.1+st.9`で登録し直し、VS Codeで`CMake: Delete Cache and Reconfigure`を実行してF7で確認する。ツールチェーンを入れ替えた場合は、既存キャッシュの`CMAKE_MAKE_PROGRAM`とコンパイラの実体を確認する。

復旧後の2026-12-06 15:17、CMakeキャッシュがバンドルのNinjaを参照し、使用コンパイラがGCC 13.3.1であることを確認した。VS CodeのReleaseビルドは全68ステップを完了し、`robotrace_v2.elf`をリンクして終了コード0を返した。ADCの型不一致などの警告は残る。実機への書込みと動作は未確認。

`record-failures` Skillは利用可能な一覧とローカル検索で見つからず、リポジトリ指定先に直接記録した。
