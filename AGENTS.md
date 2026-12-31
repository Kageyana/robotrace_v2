# AGENTS.md

## 1. 目的と方針

ロボトレース競技用の機体・回路・STM32ファームウェアを開発する。再現性、完走率、ラップタイム短縮の順で判断し、実機で検証できる変更を優先する。

- 日本語で簡潔に回答する。変更内容・理由・確認結果・実機で未確認の事項を報告する。
- 依頼に必要な範囲だけ変更し、ユーザーの既存変更を戻さない。コミットメッセージは日本語とする。
- 本書は現在の方針・構成・参照先を管理する。実装履歴、個別走行の結果、過去の仕様を重複掲載しない。
- 安全・作業方針は本書を優先する。本書と実装が異なる場合は差を明示し、方針変更が必要なら提案する。無断で安全条件を変更しない。

## 2. 作業の入口

リポジトリルートは`D:\robotrace\robotrace_v2`、ファームウェアルートはその下の`robotrace_v2/`。

| 対象 | 場所 |
| --- | --- |
| アプリケーション | `robotrace_v2/Core/Src/`、`robotrace_v2/Core/Inc/` |
| CubeMX・ビルド | ファーム直下の`robotrace_v2.ioc`、`CMakeLists.txt`、`CMakePresets.json`、`cmake/` |
| 開発設定 | リポジトリ直下とファーム直下の`.vscode/`。配置は実在一覧で確認する |
| 機体 | `Machine/robotrace_v3.STEP`。現在の実機との一致は別途確認する |
| 回路 | `Circuit/`内の`robotrace_v2_main_v2/`、`robotrace_v2_Linesensor/`、`robotrace_v2_Sidemarker/`、`robotrace_v2_Extended_UI/` |
| 解析 | `analysis/script/`にスクリプト、`analysis/`に結果 |
| 生成物・ローカル検証 | `build/`、`robotrace_v2/build/`、`robotrace_v2/Debug/`、`validation/`。生成物をソースとして編集・コミットしない |

該当作業では次のSkillを使う。最初の実作業前に[共通事前確認](doc/skill-execution-preflight.md)を読み、分野固有の注意点は各Skillの参照へ進む。

| 作業 | Skill |
| --- | --- |
| ログ解析・比較・可視化 | [.agents/skills/robotrace-log-analysis/SKILL.md](.agents/skills/robotrace-log-analysis/SKILL.md) |
| PID・速度FF・速度・スリップ調整 | [.agents/skills/robotrace-tuning/SKILL.md](.agents/skills/robotrace-tuning/SKILL.md) |
| ビルド・書込み・ST-Link/GDB | [.agents/skills/robotrace-flash-debug/SKILL.md](.agents/skills/robotrace-flash-debug/SKILL.md) |
| 機体・回路・配線・ピン | [.agents/skills/robotrace-hardware-review/SKILL.md](.agents/skills/robotrace-hardware-review/SKILL.md) |
| SD設定・保存・復旧 | [.agents/skills/robotrace-sd-settings/SKILL.md](.agents/skills/robotrace-sd-settings/SKILL.md) |

再利用可能な失敗は`record-failures`を使い`doc/失敗事例/`へ記録する。関連事例を調査前に検索し、再発は既存記録へ追記する。Skill実行の失敗は同じ作業で該当手順も更新する。共通対策は共通事前確認、分野固有対策は該当Skillの参照、発生事実と証拠は失敗記録に置く。検証できるまでは`open`とし、回避成功と根本解決を区別する。

ログビューワー`robotracelogviewer`の失敗は`F:\Dropbox\Document\robotrace\Log\log\doc\失敗事例`へ保存する。

## 3. 実機・単位・安全条件

使用機体はrobotrace_v2。基板は上表の4基板。ラインセンサー10個（左右5個）、マーカー2個、駆動モーター・エンコーダ各2個、BMI088・ディスプレイ・microSD各1個、ボタン5個を前提とする。吸引ファンは使用しない。

- 距離mm、速度m/s、角速度deg/s、時間ms、電流A、電圧V。制御周期1ms。
- 速度上限10m/s、加速度上限20m/s²、正規化モーター指令と実DUTYはそれぞれ-1000～1000。電圧指令は現在のバッテリー電圧以下。LiPo 2S・満充電8.4Vを前提とする。
- `motorCommandOutSynth(trace,speed,yawRate)`は左=`speed+trace+yawRate`、右=`speed-trace-yawRate`。公称指令1000は`MOTOR_COMMAND_NOMINAL_V=7.1V`。`batteryVoltage_V`は1msの有効ADサンプルをLPFした値で電圧補償に使う。
- 高速走行前はセンサー初期化成功と7.5V以上を確認する。7.5Vは運用チェック値で、自動走行禁止条件ではない。低速確認や通常書込み後の空転を一律必須にしない。
- テストと本番は室内。緊急停止の一時無効化は「デバッグで発進せず停止する場合」または「低速走行で停止する場合」に限り、理由・対象条件・実機リスクを明示する。
- `patternTrace=11～99`では全10素子が100未満の状態が20ms続くと`STOP_LINESENSOR_UNBRIGHT`（5）。1個でも100以上なら継続時間をリセットする。全モードに適用し、PATH系のTRACKING・クロス状態を除外しない。中央4素子の明部継続停止はPATH系以外。閾値は`emergencyStop.h`を正とし、検出時間と制動時間・停止距離を区別する。

### 座標と換算

- XY原点はスタートマーカー。角度・ジャイロZはCW正、前進モーター・左右エンコーダは正。ライン`sensor[0]`は左端、`markerSensorL/R`は実機左右。
- BMI088生加速度+Yはユーザー確認済みの機体前方。`BMI088getAccele()`でYを反転しない。他軸の物理方向はこの確認から推測しない。
- 機体値はタイヤ径23.5mm、トレッド幅11mm、駆動ギア12:41（モーター12歯、車輪41歯）、エンコーダ512カウント/回転・4逓倍とする。距離と速度の換算には`calibrationConstants.h`の実測値91,458 pulse/mを使う。`PULSE_MILLIMETER=PULSE_METER/1000.0F`とし、`encCurrentN`は左右平均のpulse/msとする。
- 速度FFにはモーター回転数と車輪回転数の比41/12を使う。保存済みの速度PIDゲインとライン操舵の設定は58.019 pulse/mmを基準に使い、左右輪の速度指令は現行のパルス数に換算する。
- IMU校正は同ヘッダの100サンプルを共通基準とする。換算・校正基準の変更には実測校正とログ受入条件の再検証を伴う。
- BMI088 SPI2はAPB1 45MHz/8=5.625MHz。`.ioc`と生成コードを一致させる。
- ハード変更はSTEP・KiCad回路図/PCB・`.ioc`・関連ソースを確認する。コード内パラメータを基準とし、設計・実測との不一致を明示する。未確認寸法や回帰で求めた経験値を実機寸法へ転記しない。

## 4. 実装・ビルド・割り込み

STM32F446RETx、ARM GCC、C11、CMake 3.22以上、Ninja、STM32CubeCLTを使用する。ファームウェアルートを明示workdirとして実行する。

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
```

通常確認は通常ログのDebug/Releaseの2構成。`-Wall`有効、`-Werror`無効で、新規warningを追加しない。ツール不足・失敗を成功と報告しない。`-u _printf_float`・`-u _scanf_float`を明確な理由なく削除しない。

CLIでのSWD書込み・ST-Linkデバッグは許可済み。ただし機体とST-Linkが接続されている場合だけ行い、デバッグ中は実走行しない。操作順序は書込み・デバッグSkillに従う。

### ソース編集

- 対象の`.c/.h`を先に読み、既存のモジュール境界と命名に従う。CubeMX/HAL/CMSIS/ミドルウェア変更は最小限とし、`USER CODE`領域を維持する。
- 文字化けコメントは周辺コードから意味を確認して日本語UTF-8へ直す。依頼外の広範囲整形はしない。
- 新規`Core/Inc`・`Core/Src`ファイルには「インクルード」「グローバル変数の宣言、定義」「プロトタイプ宣言」の3見出しを既存の`//====================================//`書式で置く。空でも見出しを残す。
- 追加関数の直前に既存書式の概要コメントを置く（`モジュール名`、`処理概要`、`引数`、`戻り値`）。日本語で引数・戻り値の意味と単位を明記する。
- 調整マクロは対応ヘッダの「調整パラメータ」へ集約し、意味・単位・倍率・周期を記す。SD設定は既定値と許容範囲を分け、有効なSD値を優先する。実装専用の別名・フラグは`.c`に置く。
- 出力・センサー・目標値には飽和、範囲検査、フェイルセーフを保つ。制御変更ではノイズ・分解能・ドリフト・電圧・モーター限界・周期を考慮する。動的メモリ確保は原則使用しない。

### 周期と共有メモリ

- TIM6→`Interrupt1ms()`がエンコーダ・IMU・電圧・制御・PID・停止判定を処理する。PATH系は自己位置積分→経路更新→PIDの順。ISR内にSD実書込み、表示更新、delay、重い文字列整形を追加しない。
- 走行中・ゴール停止・緊急停止の目標速度とモーター出力は、同じISR内の`runMotorOutput1ms()`と`runStateUpdate1ms()`が更新する。SD書込みはまれに40～70ms止まるため、走行中の出力や停止判定を`loopSystem()`へ戻さない（[事例](doc/失敗事例/2026-12-29-sd-write-froze-motor-output.md)）。
- TIM7は0.5ms→10分周で5msごとにログ要求。実書込みは`loopSystem()`側の`logWriteTask()`。
- TIM3とADC/DMAがセンサーLED位相・取得を担当する。TIM6の運転時優先度は起動時に3へ変更し、TIM3=1・ADC DMA=2を優先する。制御入口で10素子と更新件数を固定し、途中の完成値は末尾で一括公開する。取得・制御・ログの責務を混ぜない。
- `runMemory.h`はDISTANCE計画＋SLIP作業領域とPATH領域を静的unionで共有（78KiB以下、PATHは61.7m・DISTANCEは65mまで）。停止中・ログ非記録中・FatFsロック下で旧計画を無効化して切り替える。ログ用メタデータは共有領域外。
- 停止後のログ転送バッファ（`logTransferMailbox`のデータ部と`logTransferColumnModel`）は、`runMemory.c`の共用体`sharedRunRam`で`runMemory`と同じ番地に重ねる。転送は`runMemoryReleaseForTransfer()`で計画を無効化してから書き込み、次走の計画はSDのログから作り直す。PCが常時読み書きする先頭76Bのヘッダは重ねない。`PATH_ROUTE_MAX_POINTS`など`RunMemory.path`の配置を変えたら、`STLink-bluetooth/robotrace-auto.py`と`robotrace_sim/simulator/firmware.py`の読取位置も確認する。
- リンカは`STM32F446XX_FLASH.ld`、スタック予約8KiB（`_Min_Stack_Size=0x2000`）を`_sbrk()`の上限にも使う。RAM/スタック変更は両構成の配置と実機最大使用量を別々に確認する。
- ログI/Oの12KiBは走行中の2KiB×6本、停止中の先読み・XY補完（先頭6KiB）で共有する。停止後の計画XYだけをRAM上の実計画から同じbinへ補完し、CRCの全件検証を維持する。詳細は[共有RAM](doc/shared-run-ram.md)・[ログ処理性能](doc/log-processing-performance.md)。

## 5. 制御・設定の参照先

`Core/Inc`と`Core/Src`は以下ではファーム直下を指す。

| 対象 | 定義・実装 |
| --- | --- |
| 速度・加速度 | `speedParameters.h`の`SPEED_PARAM_FIELDS`、`control.c`、`courseAnalysis.c`、`pathFollower.c`。共通・DISTANCE系・PATH群・PATH系最高速度群に分ける。SD保存54項目。旋回の目標速度は群ごとの横加速度（R300以上用とR100用の2値）から`sqrt(横加速度×半径)`で求め、直線速度を上限とする。メタデータは走行で使った群の値を従来の15キーと`latAccel`・`latAccelR100`で出力する（4096B上限、残り約50Bの見込み。ブランチ名の長さでも変わる）。[速度パラメータ群](doc/speed-parameter-groups.md) |
| PID・速度FF | `PIDcontrol.h/.c`、`setup.c`。[走行モード別ゲイン](doc/mode-control-gains.md) |
| ライン校正・取得 | `lineSensor.h/.c`。[取得優先度](doc/line-acquisition-priority.md) |
| 緊急停止・マーカー・ゲイン切替 | `emergencyStop.h/.c`、`markerSensor.h/.c`、`control.h/.c`。[計画ROCゲイン切替](doc/plan-roc-gain.md)、[DISTANCE/SLIPのマーカー補正](doc/marker-distance-correction.md) |
| BLE手放し運転 | `remoteRun.h/.c`、`remoteRunGate.h`、`setup.c`、`control.c`。[仕様と使い方](doc/ble-auto-run.md) |
| スリップ | `slipDetection.h/.c`、`IMU.c`、`courseAnalysis.c` |
| 経路・自己位置・白線 | `pathFollower`、`pathFusion`、`pathObservation`、`pathProgress`の各`.h/.c` |
| モーター・電圧 | `motor.h/.c`、`battery.h/.c` |
| SD・自動走行 | `SDcard`、`sd_functions`、`autoRun`、`logSource`の各`.h/.c` |
| コースアウト後の帰還 | `courseReturn.h/.c`、`control.c`。[コースアウト後の帰還](doc/course-out-return.md) |

有効なSDの`./setting/*.txt`をコード既定値より優先する。SDなしは警告の上で走行可能だが、IMU・ライン校正の正常性は必要。欠落・不正値の修復とI/Oエラーは区別し、保存形式と例外はSD設定Skillを参照する。`lsval.txt`破損・無効校正値では走行禁止。`auto_run.txt`読込/修復失敗は自動走行禁止。

- PID/速度FFはBASE（一次/PATH/SHORTCUT）とCURVE（DISTANCE/SLIP/PATH_CURVE/SHORTCUT_CURVE）の2組。Grpで選んで調整し、保存値と走行中の一時ゲインを区別する。開始前に実モードの値を平均・左右速度PIDへ同期する。
- Shortcut画面の7項目はRAMへ即時反映し、手動または自動1走目の開始前に保存する。UI表示の実値とSDの倍率付き整数を区別する。保存前の電源断では失われる。
- UIは無変更時に再描画せず、DMAが参照する送信領域は完了まで不変とする。単発/連続DMAと同期転送を排他する。解析画面は結果描画完了後に連続転送へ戻す。詳細は[解析中表示](doc/analysis-loading-ui.md)。
- `bst500`既定値は1.5m/s。有効な保存済み値は初期値変更を理由に上書きしない。
- IMU温度係数は`imu_temp.txt`にdeg/s/°C×1000000、-100000～100000で保存する。欠落・破損は0へ修復し、温度異常時はその走行の温度補正を停止する。
- 自動帰還は既定で無効。センサーテストの`Auto Return`で中央ボタンを押すと切り替わり、`./setting/course_return.txt`へ`0`（無効）または`1`（有効）を保存する。起動時にSDなし・設定読込不可の場合は無効とする。

## 6. 走行モード・開始・停止

`courseAnalysis.h`の`BOOST_*`と`autoRun.h`の要求方式を区別する。

| 方式 | optimalTrace | 経路・速度 |
| --- | --- | --- |
| 一次 | 0 | 通常ライン走行。後続の基準ログを取得 |
| DISTANCE | 2 | 一次の距離・曲率からPPAD速度計画 |
| SLIP | 2 | 一次計画へ同じ一次参照の直前DISTANCEのスリップを反映。要求方式・`slipSourceLogNumber`で識別 |
| SHORTCUT | 3 | 一次経路をLevel 1回廊で短縮し、短縮後の曲率と横加速度で速度を決定 |
| PATH | 4 | 一次経路を20mm再標本化し、経路の曲率と横加速度で速度を決定 |
| PATH_CURVE | 5 | PATH形状。曲率と横加速度で速度を決定 |
| SHORTCUT_CURVE | 6 | SHORTCUT形状。一次曲率と横加速度で速度を決定 |

番号1は廃止・再利用禁止。未定義モードを拒否する。DISTANCE/SLIPはDISTANCE系の直線速度・横加速度・加減速度を使う。PATH系4方式は、SD保存の`pathSpeedSet`で選んだPATH群またはPATH系最高速度群の直線速度・横加速度・加減速度を使い、`PATH_CURVE_MAX_SPEED_MPS`（10m/s）を上限とする。PATH・SHORTCUTの固定速度上限は廃止した。加減速・先行減速・機体上限を維持する。

PATH系は制御版32、推定器4、曲率FF3、白線地図版4、進捗補正版7（[横滑りモデル](doc/path-slip-model.md)）。4方式で白線地図・自己位置推定・未照合加速保留を共用する。一次地図の弱い単一白線は前後の通常観測の中点に最も近い実測点を選び、整合する孤立点だけを採用する。前後照合では各反復で投影先のない履歴点を最大2点まで除外し、対応済み16点以上を必要とする。通常法線補正に加え、`pathProgress`が白線履歴から識別可能な前後差だけを段階適用する。前後差120mm以内・前後0.5mm/1ms（受理した補正先は到達・400ms・別解や不一致まで保持）、法線0.2mm/1ms、合計位置0.55mm/1ms、方位0.02deg/1ms、bias±5deg/sを上限とし、生距離・CSV XYを変更しない。版30のPATH系はマーカー自己位置補正を実行しない。`lineAlpha_x1000=0`でEKFと新しい前後補正を無効にする。

短縮保護域では白線補正・ライン退避を禁止するが、白線監視・未照合加速保留・減速・喪失停止を継続する。明部なしと有効照合なしを区別し、`pathObservation.h`の時間/距離条件で注意・自己位置喪失（停止7）を判定する。詳細は[白線信頼度](doc/path-confidence-fusion.md)・[進捗補正](doc/path-progress-correction.md)・[短縮候補](doc/shortcut-candidate-limit.md)・[曲率可変速短縮](doc/shortcut-curve.md)。文書内の過去版説明を現行コードの指定として使わない。

速度計画は停止中に生成する。丸め前の一次座標由来の半径、クロス前後100mmの直線扱い、R700以上の符号付き曲率平滑化、`decelLeadMm`を維持する。[計画ROCフィルタ](doc/planning-roc-filter.md)・[丸め前曲率](doc/path-unrounded-speed.md)を参照する。

スリップはACTIVE_V2（検出器4）。縦FastはON/OFF=10/8m/s²、横は時間整合した候補版5で6.7/4.5m/s²・LPF0.8、継続3/5ms。SLIP計画3はindex別のON記録数/全記録数を使う。未観測を増速せず、毎回一次計画から生成する。旧V1/SHADOW切替や未検証の滑り距離補正を導入しない。

### 開始と終了

- 初期化でIMU・ライン異常は開始禁止。SD・電流センサー異常は警告、拡張UIなしは走行可能。BMI088は通信・ID・設定読戻しを確認し、ジャイロreset後30ms以上待つ。
- 発進待ち・ライン消灯中の設定画面・走行後のリセット待ちではWFIを使い、TIM3からADC2の4入力を1msごとに取得する。IMU表示・校正・カウントダウン・自動の次走解析や、モーター／PIDの駆動試験では連続取得に戻す。復帰時は電流平均窓を新しい32組で更新する。
- IMUを使わない待機と走行後のリセット待ちではBMI088を休止し、IMU表示・IMU校正・発進準備で復帰させる。復帰の安定待ち・設定読戻し・データ読出しが完了してから取得を再開し、切替異常では発進を禁止する。
- 自動1走目前は保存値の有効性によらず旋回校正し、有効値を固定して白線へ復帰する。無効値・白線ロスト・時間切れは開始禁止。既存の開始前ラインPIDを使い、角速度PIDと重ねない。校正完了のRAM判定はSD保存から独立させる。
- 全走行で3秒カウントダウンし、開始2秒後からIMU/電流校正。正常完了と設定保存まで停止を維持する。設定保存は手動/自動1走目だけで、2～5走目はスキップする。
- 自動は最大5走、1走目は一次固定。既定2～5走目はDISTANCE→SLIP→PATH→SHORTCUT。起動時の`auto_run.txt`に従い、SDで編集後は再起動する。PATH系の行には速度群（PATH/MAX）を指定でき、省略した走は画面のPATH SETに従う。SLIP直前はDISTANCEに限る。解析元欠落・解析失敗・ログ保存失敗では次走を開始しない。緊急停止は、自動帰還に成功しログを保存できた場合だけ次走へ進み（走行回数は失敗分を含めて最大5）、それ以外は系列を中止する。一次が緊急停止したら一次をやり直し、DISTANCEが緊急停止して次がSLIPならDISTANCEをやり直す。他の方式は次の方式へ進む。
- PATH経路元は検証済み一次binに限る。形式1・正常終了・閉路・行数・IMU校正・距離換算を検査する。ゴールX閉じずれ±60mm超または非有限は`closureReason=8`。経路生成・延長失敗や容量超過も開始禁止。
- 通常は`COUNT_GOAL`を2に設定する。自宅コースで周回デバッグするときは6に設定することがある。`SGmarker`にはスタートマーカー通過の1回が含まれる。
- 全モードで`SGmarker>=COUNT_GOAL`になると、`PATTERN_GOAL_STOP`（101）の停止処理へ移る。停止保持の終わりまで、一次走行と同じ角速度FBライン追従＋左右輪速度PIDを使う。速度目標はゴール直後から0とする（2026-12-24ユーザー指定。以前の減速傾斜と50mmの`stop`速度は廃止し、`stop`は現在どこにも使わない）。全力逆転はタイヤが滑って操舵が効かずスピンするため、`limitWheelBrakeForSteering()`でブレーキ・操舵・1輪の合計の力と目標角速度を制限する（`PIDcontrol.h`の`GOAL_STOP_*`）。ブレーキは操舵の大きさによらず確保する。自宅コースはゴールマーカーからスタートマーカーまで490mm（競技規定より短い）で、この間に止める。判定がマーカー始端の68～80mm後なので、判定から410mm以内とする（[経緯](doc/失敗事例/2026-12-19-goal-stop-step-brake-spin.md)）。経路追従と白線照合による停止判定は終了する。
- 正常停止・緊急停止とも、停止開始後の平均エンコーダ速度0の初回検出を起点に、100 ms（`RUN_STOP_HOLD_MS`）は速度目標0のPID出力を保持し（操舵は、正常停止ではライン追従を続け、緊急停止では0。正常停止で車輪も向きも止まっている間は出力0）、その後モーター出力0→ログ確定→次走準備とする。単純delayへ置換しない。
- 自動帰還が有効で、完全逸脱（停止5）またはPATH系の自己位置喪失（停止7、軌跡逸脱）で停止し、スタートマーカー通過後・IMU/ライン校正正常なら、SDへのログ保存の完了後に自動帰還する（そのログはBLE送信せず、後でSDから取り込む）。スタートマーカー基準のオドメトリでゴール→スタート間の直線へ横から垂直に進入し、白線捕捉後にスタート方向へ旋回、低速追従でスタートマーカー手前に停止して発進待ちへ戻る。帰還中は走行中の緊急停止判定を使わず、専用の時間・停止・白線喪失監視とスイッチ中止を使う。中止時はリセット待ちへ移る。
- BLE手放し運転（`remoteRun`）は、PCの`robotrace-auto.py`だけで旋回校正から走行・ログ送信まで行う。受付は電源ONまたは前走の正常終了から180秒・10走まで。5秒の予告、白線確認、PCの生存信号を発進条件とし、校正・走行中に信号が1秒途切れるかPCが停止を指示すると止める（走行中は停止8）。スイッチ操作・動作後の異常終了では次の電源投入まで受け付けない。PCの速度・加減速度・PIDゲインはその走行のRAMだけに使い、終了時に戻す。SDへは保存せず、自動帰還もしない。条件を変えるときは[BLE手放し運転](doc/ble-auto-run.md)と試験も更新する。

## 7. ログと検証

ログ定義の正は`Core/Inc/log_schema.h`、型付き機体読込は`logSource.h`。自己記述RLOG v2・派生計算版2、CRC32/IEEEを使用する。通常Debug/Releaseはともにprofile=1。詳細profile=0はスキーマ検証用で、専用CMake構成を追加しない。

| 保存対象 | 通常profile=1（CSV列/B） | 詳細profile=0（CSV列/B） |
| --- | --- | --- |
| 一次/DISTANCE/SLIP | 65/168 | 71/177 |
| PATH/SHORTCUT/PATH_CURVE/SHORTCUT_CURVE | 67/184 | 73/193 |

CSV列数は派生列を含み、Bはbin保存レコード長。列位置は方式・世代で異なるので列名で読む。

メタデータは走行概要・参照ログ→ビルド→記録形式→速度→PID/FF→経路設定・診断→スリップ→IMU→ライン校正→距離・一次経路検証の順で出力する。読込は位置に依存せずキー名で行う。項目の分類と値の採取時点は[ログメタデータ](doc/log-metadata.md)を参照する。

メタデータの`optimalTrace`は`PRIMARY/DISTANCE/SLIP/SHORTCUT/PATH/PATH_CURVE/SHORTCUT_CURVE`の文字列で保存する。内部の数値モードは上表のまま。機体読込は`logMetadataReadMode()`で方式名文字列だけを受理し、旧数値形式は拒否する。SLIPは内部番号2へ変換する。

- 5mm距離記録（1ms更新制約あり）。`cntlog`はU16時刻。`x/y`は生左右平均距離と保存`imuAngle_Z`の両端平均から再構成し、融合後の`pathPose`とは異なる。
- 一次/DISTANCE/SLIPはライン使用周期診断とスリップ9列を保存し、PATH系は経路・補正・計画XY・前後進捗診断を保存する。PATH系にないスリップ列を正常0と扱わない。
- `filteredROC_mm`は同じ行のindexに対応する計画一次半径。一次・未計画・範囲外・PATH延長部の0は未定義。瞬時`ROC`や短縮後の幾何半径と区別する。
- PATH進捗診断は区間Delta/Countと走行累積を区別し、候補値はvalid/age/理由を併用する。マーカー補正列は版30では0。意味と単位は[進捗補正](doc/path-progress-correction.md)・[ライン診断](doc/line-control-log.md)・[計画ROC列](doc/filtered-roc-log.md)を参照する。
- 終了時は番号付きbinを確定し、機体でCSV化しない。起動時はヘッダ・スキーマ・実長・未確定tmpを確認する。次走計画の解析元を開く時は、現在の`PULSE_METER`とログの`encoderPulsePerMeter`が一致することと、全CRCを確認する。未取込原本を機体で自動削除しない。
- PC取込は`C:\tools\AutoCopyCsvFromSd`、CSV保存先は`F:\Dropbox\Document\robotrace\Log\v2`とする。CSV変換では各ログに記録された`encoderPulsePerMeter`を使う。temp原本保持・全CRC・コピー照合後のSD削除については[PC取込](doc/pc-binary-log-import.md)を参照する。
- 上記CSVフォルダ（`Log\v2`）の共有リンク（閲覧用）: <https://www.dropbox.com/scl/fo/jmux8hetaivtp89k4mdo0/AFoAipC3dMVJmL4hORZ2T40?rlkey=0zridmlec1biswq0pncbj477d&st=ajowjjfk&dl=0>
- `Log\v2`とその配下は、`robotrace_v2`のリモートリポジトリにある共有リンクから閲覧できる。氏名、連絡先、ユーザー名を含むパスなどの個人情報は保存しない。保存前にフォルダ名、ファイル名、CSVのメタデータ、ログ一覧、移動記録、バックアップの中身を確認する。
- `fwVersion/gitCommit/buildDate/buildTime/branch`、要求方式・参照番号・校正・設定を確認する。保存ビルド情報だけで実機への配置一致や走行日を断定しない。

制御変更は両構成ビルドと割り込み競合、ログ形式変更は最初の実ログ、`.ioc`変更は再生成・ビルド・GPIO競合を確認する。ローカル検証入口は`validation/`の実在一覧から選ぶ。履歴文書にあるだけの不在スクリプトを実行済み扱いしない。

性能採用には変更後の同条件10本以上を確認する。ホスト再生・内部XY・正常終了だけで物理的な完走を保証しない。新たな試走を自動開始せず、実機で残る確認を報告する。

ログ列/意味、単位、走行モード、ハード構成、安全条件を変更したら本書の該当箇所も更新する。手順や事例を日付付きで追記し続けず、正本を更新して参照する。
