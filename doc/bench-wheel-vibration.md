# 車輪を浮かせた状態での上下振動の計測

[Issue #130](https://github.com/Kageyana/robotrace_v2/issues/130) の比較用に、車体の Z 加速度と左右エンコーダを取得する。空転時のエンコーダ換算速度で、走行速度や摩擦係数は測らない。車輪・ギア・支持台の影響を含む。10月の2:1と違う構成で測った場合は区別する。

## 準備と停止

- 機体を台へ固定し、四輪を浮かせる。回転部に周囲の物や手が触れないようにする。機体のそばに、電源をすぐ切れる人がいる状態で実施する。異音、固定の緩み、電源の電流制限が見られたら、その場で電源を切る。
- 通常ファームウェアへ戻せることを先に確認する。現在の Flash と一致する保存済み ELF を照合し、別名で保存する。書き込まれているファームウェアが不明な状態で上書きしない。SDカードおよび BLE プローブ自体のファームウェアは変更しない。
- 通常の `Debug` / `Release` では無効。空転専用ビルドでは通常の走行ループは実行されない。電源投入だけでは回転しない。最初は規定の低い指令値200を使い、装置が目的の速度に達したかは記録値で判断する。

```powershell
# ファームウェアルート（robotrace_v2/）で実行
cmake --preset Debug -B build/Issue130BenchDebug -DROBOTRACE_BENCH_WHEEL=ON
cmake --build build/Issue130BenchDebug
```

照合が取れた場合に限り、空転専用 ELF を既存の BLE 書き込み手順で導入する。書き込み後、画面に `BENCH: WHEELS UP` と `Hold center 1 s` が表示される。中央を1秒押し、`Release to start` が表示されたら離す。押し直すと中止される。再計測は電源を入れ直して開始する。

0.5秒の静止、0.35秒の増速、2.15秒の一定指令、0.5秒の惰行を、5msごとに記録する。電圧範囲外、エンコーダ換算値3.5m/s超、IMU読取失敗、ボタン入力でPWMをゼロにし、不完全な計測として終了する。制御が止まった場合に備え、空転専用ビルドでは独立ウォッチドッグが実行を監視する。回転中のデバッグ停止・ブレークポイント・単ステップ操作は禁止し、実機の停止手段は電源遮断を優先する。

### ウォッチドッグを停止させないBLE書き込み

通常のOpenOCDでは、STM32F4の `examine-end` がデバッグ中に独立ウォッチドッグを停止させるビットをセットする。この設定はシステムリセットでは消えず、電源投入リセットで消える（[STM32F446 RM0390 §33.16.4](https://www.st.com/resource/en/reference_manual/dm00135183-stm32f446xx-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf#page=1299)）。前回の試験はその設定を検出し、回転せず停止した。`benchFreezeAtInit` は初期化時、`benchFreezeAtAbort` は独立ウォッチドッグの停止設定を初めて検出したときの `DBGMCU_APB1_FZ` を保存する。中止理由6がこの検出に対応する。

リポジトリルートで次を実行し、実機へ接続せずに空転専用設定の読み込みを確認する。

```powershell
python tools/bench_wheel_flash.py --openocd C:/tools/openocd/bin/openocd.exe --ble-root D:/robotrace/STLink-bluetooth
```

このスクリプトは起動中のプロセスだけで一時設定を使う。インストール済みOpenOCDや常駐受信の設定は変更しない。照合した復元用ELFと512 KiBの原本があることを確認し、電源を入れ直してから、ユーザーが電源をすぐ切れる状態で `--flash <計測ELF> --elf-sha256 <計測ELFのSHA-256> --address <対象BLEアドレス> --rollback-bin <原本> --rollback-elf <復元ELF> --rollback-sha256 <原本のSHA-256> --supervised` を付ける。書き込みと全領域の検証には既存の `flash-full.py` を使う。書き込み前に常駐受信を一時停止する。

書き込み後、常駐受信を停止したまま専有ブリッジを待ち受けさせる。ブリッジがないと常駐受信が約90秒で再開するため、`--pause` だけで長時間の待機はしない。回転中はOpenOCDやGDBを接続しない。停止後に読み出す場合、標準の `examine-end` でウォッチドッグ停止ビットがセットされないよう、そのセッションだけ次の指定を `init` より前に加える。

```text
-c "stm32f4x.cpu configure -event examine-end {mmw 0xE0042004 0x00000007 0}"
```

始動前の停止状態を確認するときも、同じ読み取り専用の指定を使い、`DBGMCU_APB1_FZ` のビット12が0で、試験状態が Ready であることを確認する。確認後にOpenOCDを閉じ、専有ブリッジだけを保持する。復元後は512 KiBを読み直し、原本のSHA-256と比較する。

## BLEデバッグ経由の回収

`Done: keep powered` と車輪停止を確認してから、既存の BLE SWD デバッグ経路で SRAM を読み出す。空転時に GDB を接続したままにせず、回収時もターゲットを halt や reset しない。常駐受信と手動ブリッジを同時に動かさない。ハードコードした SRAM アドレスを使わず、試験に書いた ELF で次を確認する。

```powershell
arm-none-eabi-nm -S build/Issue130BenchDebug/robotrace_v2.elf | Select-String benchWheelCapture
```

出力された `benchWheelCapture` のアドレスから `0x1600` バイトを OpenOCD の `dump_image` で取得する。2回読み出して SHA-256 を照合し、同じなら下のスクリプトを実行する。空転専用 ELF のまま試験を終えず、先に照合した通常ファームウェアへ戻して読み戻し検証を行う。実機の停止と復旧はビルド成功だけで確認済みとしない。

```powershell
# リポジトリルートで実行
python analysis/script/decode_bench_wheel.py <snapshot.bin> <capture.csv>
```

CSVには時刻、区間、正規化指令、Z加速度[g]、毎msのエンコーダパルス、換算速度[m/s]、機体ADCによる電圧[mV]が入る。端末には各区間のZ加速度の平均を引いたRMSが表示される。指令値は生のPWMデューティではない。安定化電源の設定値や電流制限は別に記録する。比較には同じサンプル周期・処理・速度帯を使い、200 Hz 収録の折り返しや支持台の影響を考慮する。生データと実機の保存ファームウェアは Git に追加しない。
