# 車輪を浮かせた状態での上下振動の計測

[Issue #130](https://github.com/Kageyana/robotrace_v2/issues/130) の比較用に、車体のZ加速度、左右エンコーダ、電源電圧、PWM比較レジスタを記録する。車輪の換算速度であり、床面での走行速度や摩擦係数ではない。10月の2:1と違うギア構成で測ったら記録に添える。

## 準備と停止

機体を台へ固定し、四輪を浮かせる。回転部の周りに手や物を置かない。すぐ電源を切れる人が機体のそばにいるときだけ測る。異音、固定の緩み、安定化電源の電流制限が見られたら電源を切る。安定化電源の電流制限とファームウェアの電流計測は別であり、この計測ではモーター電流は測らない。

先に現行Flashの全512 KiBを2回読み、SHA-256の一致と復元用ELFの内容を確認する。元に戻せる像がない状態で書き込まない。空転専用ビルドは通常の走行ループとSDログ処理を使わない。CPUが停止しても独立ウォッチドッグを止めない。通常のDebug/Releaseでこのモードは無効になる。

```powershell
# ファームウェアルートで、初回の200上限プロファイルをビルド
cmake --preset Debug -B build/Issue130BenchAuto -DROBOTRACE_BENCH_WHEEL=ON -DROBOTRACE_BENCH_WHEEL_COMMAND=200
cmake --build build/Issue130BenchAuto
```

上限はビルド時に固定され、既定は200。ソフトウェアのビルドと保存形式は100刻みで1000まで対応するが、ビルドできても実機で安全に回せることは示さない。上の指令を使う前に、下の指令で得た速度と電圧、機体と固定具の許容条件、作業者の承認を確認する。

速度による即時停止の基準は既定で3.5 m/s。別途検証する場合だけ、ビルド時に `-DROBOTRACE_BENCH_WHEEL_SPEED_MM_S=4500` を指定できる。4.5 m/sを指定しても、次の指令へ進むときの3.0 m/s・3.25 m/sの判定と電圧条件は変わらない。4.5 m/sを設定できることは、この速度での実機試験の結果ではない。

ADC2のDMAで新しい電圧サンプルが取れたときだけ電圧換算と平滑化を行う。新しい換算値が5.0〜8.8 Vの外にある場合や、更新が5 ms以上途切れた場合は、古い電圧を使って計測を始めない。始動操作後ならPWMがゼロになり、停止理由は電圧（2）が記録される。個別の異常はRAMの `benchBatteryFault` に1（入力範囲外）または2（更新停止）として記録される。既定では平滑化後の7.5〜8.5 V停止条件を使う。電圧降下を別途検証するビルドでだけ `-DROBOTRACE_BENCH_WHEEL_MIN_MV=6000` を指定できる。指定した場合は、新しいADCの換算値または平滑化後の値が6.0 V以下で始動せず、動作中はPWMがゼロになる。どちらのビルドも、動作中の上限は8.5 Vで、次へ進むときに使う前の指令の最高電圧は8.350 V以下とする。最低電圧は通常の計測用ビルドでは7.650 V以上、6.0 Vを指定したビルドでは6.000 Vを超える必要がある。前の指令の電圧に有効な記録がない場合は次へ進まない。

main_v2回路では、ESN7403通過後の `+BATT` から[MP6551](https://www.monolithicpower.com/en/documentview/productdocument/index/version/2/document_type/Datasheet/lang/en/sku/MP6551GQB/document_id/9795/)と、5 Vを作る[TPS63070](https://www.ti.com/lit/ds/symlink/tps63070.pdf)に給電する。[ADM7172](https://www.analog.com/media/en/technical-documentation/data-sheets/adm7172.pdf)は5 Vから3.3 Vを作る。この設定はIC仕様と回路図を確認した結果で、実機の過渡電圧を検証した結果ではない。

## 左右の電流センスを記録する

`ROBOTRACE_BENCH_WHEEL_CURRENT=ON` は空転計測の指令上限が400のビルドだけで使える。速度と電圧を前回とそろえるには、以下の設定を使う。既定のビルドや通常ファームウェアの電流表示は変わらない。

```powershell
cmake --preset Debug -B build/Issue130Current400 -DROBOTRACE_BENCH_WHEEL=ON -DROBOTRACE_BENCH_WHEEL_CURRENT=ON -DROBOTRACE_BENCH_WHEEL_COMMAND=400 -DROBOTRACE_BENCH_WHEEL_SPEED_MM_S=4500 -DROBOTRACE_BENCH_WHEEL_MIN_MV=6000
cmake --build build/Issue130Current400
```

RVB4は従来の5 ms間隔のログに左右のADC平均、ゼロ点、ADC基準電圧、有効フラグ、電流の公称推定値を追加する。指令0の開始100〜499 msに、左右PWMがゼロで、エンコーダーパルスがゼロのときにだけゼロ点を記録する。各電流データは直近32個の連続するADC2サンプルの平均で、PWMと同期させていない。電流波形のピーク、RMS、PWM全周期を保証した平均は求められない。

main_v2では左J1/U7/PC0と右J3/U5/PC4の各[MP6551](https://www.monolithicpower.com/en/documentview/productdocument/index/version/2/document_type/Datasheet/lang/en/sku/MP6551GQB/document_id/9795/#page=10)の低側2経路のCM出力をまとめている。各CMネットの2.7 kΩは3.3 V側とGND側に1本ずつあり、変化分に対する抵抗は公称1.35 kΩになる。推定値はゼロ点を引いたADC平均、公称1:10,000の電流比、基準電圧から計算する。括ったCM出力の符号を保ち、モーターの回転方向や電源側電流へは変換しない。外部電流計でゲインを校正した値ではなく、電源の0.7 Aは電流制限の設定値でしかない。

`current_flags` は1が左、2が右の新規でクリップしていない32サンプル、4が有効範囲のVREFINT値を確認済みであることを示す。4がない場合は初期設定の基準電圧を使う。古いADC窓、クリップ、またはゼロ点が300窓未満なら該当する推定値は空欄となる。可能な限りADC平均は残る。電流欄の追加を停止判定には使わない。

## 独立ウォッチドッグを止めない書き込み

[STM32F446 RM0390 §33.16.4](https://www.st.com/resource/en/reference_manual/dm00135183-stm32f446xx-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf#page=1299) にあるように、DBGMCUの停止設定はシステムリセットだけでは消えない。空転専用書き込みでは一時的なOpenOCD設定を使い、インストール済みの設定や常駐受信の設定を変更しない。リポジトリルートで、まず `noinit` によるオフライン確認を実行する。

```powershell
python tools/bench_wheel_flash.py --openocd C:/tools/openocd/bin/openocd.exe --ble-root D:/robotrace/STLink-bluetooth
```

元のファームウェアと復元用ELFを照合し、機体の電源を入れ直す。立ち会いが確認できたときだけ `--flash <計測ELF> --elf-sha256 <計測ELFのSHA-256> --address <対象BLEアドレス> --rollback-bin <原本> --rollback-elf <復元ELF> --rollback-sha256 <原本のSHA-256> --supervised` を付ける。書き込み前に常駐受信を停止する。回転前に試験状態 Ready、独立ウォッチドッグの開始、停止設定のビット12が0であることを読み取る。OpenOCDを閉じ、デバッガーを接続せず専有BLEブリッジだけを保持する。ブリッジなしでは常駐受信が約90秒で再開する。

## 1回の操作で自動計測する

画面に `BENCH: WHEELS UP` と `Hold center 1 s` が表示され、予定の上限が表示される。固定と電源遮断手段を確認し、表示基板の中央を1秒押す。`Release to start` が出たら離し、回転部から手を離す。PWMをゼロにしたまま、表示基板の中央ボタンが離れた状態（ADC値3800以上）と本体ボタンが離れた状態が80 ms続いてから始まる。解除待ちに方向ボタンを80 ms押すか、本体ボタンを押すと中止になる。起動だけでは回転せず、途中の指令選択やボタン操作も不要。0から上限まで100刻みで進む。

各点で0.5秒の停止、0.35秒の増速、5.00秒の一定指令、0.5秒の惰行を行う。一定指令の区間だけを5 ms間隔で1000件保存する。0の一定指令が5秒の静止基準になる。電圧・左右輪速度の各点最大値等は1 msごとに調べる。次へ進むには惰行の最後に左右エンコーダのゼロパルスが100 ms続き、前の点の電源電圧と車輪速度に余裕が必要になる。増加幅を見込んだ次点の速度が約3.25 m/sに近いとき、または前の点が約3.0 m/sに達したときは、実際に次点を回さず止まる。

実行中に7.5～8.5 V範囲外、左右輪の換算速度3.5 m/s超、IMU読取失敗、ボタン入力、前進パルス不足250 ms、制御と実時間の差20 ms超、またはウォッチドッグ停止設定が検出されると、PWMがゼロになり試験が中止される。制御が停止した場合に備え、独立ウォッチドッグが監視する。回転中はデバッグ接続や停止をせず、危険があれば電源遮断を優先する。

## 回収と復元

`Done: keep powered` または `Aborted: PWM zero` が表示され、車輪が実際に停止してから回収する。ターゲットはhaltやresetせず、OpenOCDの `init` より前にこのセッションだけの指定を入れる。

```text
-c "stm32f4x.cpu configure -event examine-end {mmw 0xE0042004 0x00000007 0}"
```

`arm-none-eabi-nm -S <計測ELF>` で `benchWheelCapture` のアドレスとサイズを求め、同じ期間に2回 `dump_image` し、SHA-256を照合する。形式3はサイズが上限で変わるため、旧形式の固定値を使わない。

```powershell
python analysis/script/decode_bench_wheel.py <snapshot.bin> <capture.csv>
```

PWM設定デューティは比較レジスタ÷周期カウント数で、実機波形の測定値ではない。CSVは一定指令区間の全チャンネルを保存し、端末に出るJSONは各点の1 msでの電圧範囲、左右輪速度ピーク、中止点を含む。中止時は、1件以上記録されていれば `--allow-partial` で有効な接頭区間だけを中止理由付きCSVにできる。未計測の点は補わない。

確認済みの元ファームウェアを復元し、再起動してから全512 KiBを読み直して作業前のSHA-256と比較する。生データや復元ファームウェアはGitに追加しない。
