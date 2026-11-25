# SD確定保存後のPC転送

現行はメールボックスv5の可逆圧縮方式。STM32でバイト差分・zigzag・適応型range codingを行い、PCで復元する。圧縮しないブロックも受信可能。SD上のRLOG v2保存形式は変更しない。

走行中の送信処理は削除した。`endLog()` がキュー排出・計画XY補完・全件検証・ヘッダ/メタデータ保存・close・binへのrenameを完了した後にだけ、`logTransferSendSaved()` を呼ぶ。`writeLogBufferPuts()` とメインループには転送処理を追加しない。

受信待機中のPCへ、更新したDKの自律読取りと認証付きBLE通知で確定binを送る。PCからの受信確認は各ファイルの開始時1回だけで、データ・完了の確認は送らない。共有領域16 KiBの下半分8 KiBに圧縮済みブロックを公開し、上半分で次のSDデータを読み、別の8 KiBへ先行圧縮する。確率モデルにはclose・排出後の既存SD作業領域のうち6,120 BをFatFsロック中だけ共有する。DKがローカルに公開ブロックを解放する。DKが読み終わるまではデータを保持し、全ファイルCRCを最後に一度照合する。v2ではブロックCRCと重複した状態読取を省く。SD原本は成功後も保持する。PCがいなければSDの再読取や待機をせず終了する。切断・ACKタイムアウト時もSD保存成功の状態は維持する。

PCが受信待機中の場合、自動走行の次走は後送の完了まで待つ。保存形式・記録周期・走行中ISR・停止条件は維持する。

SWDの共通既定値は100 kHzを維持し、DKは保存済みファイルの受信中だけ8 MHzへ変更する。終了時は100 kHzへ戻す。`--swd-speed 100`で低速受信も選べる。PCはデータ本体をバイナリで読み、最終全ファイルCRCと長さ・ヘッダ・番号を確認する。内部RLOGの全CRCの再計算は`--verify-rlog`指定時だけ行う。

```powershell
cd D:\robotrace\STLink_bluetooth
.\.venv\Scripts\python.exe .\receive-logs.py `
    --elf D:\robotrace\robotrace_v2\robotrace_v2\build\Debug\robotrace_v2.elf `
    --output .\received-logs
```

v5に対応したSTM32・DK・PC受信処理を適用し、書き込んだELFを指定して、走行前にPC受信を開始する。既定では複数の走行を受信しCtrl+Cで終了する。単発は`--count 1`。PCはSDと同じ内容の番号付きbinを保存し、既存のPC用変換器で通常CSVへ変換できる形式を保持する。

準備、転送失敗時の動作、検証方法の詳細は `D:/robotrace/STLink_bluetooth/docs/sd-log-transfer.md` を参照する。

2026-11-25の現行方式では、14122.csvから現在の保存型へ再構成し行を繰り返した3,000,000 Bを、他のBluetooth機器を停止した条件で9.890秒・9.859秒で受信した。マウスとヘッドホンの両方を接続した追加測定は20.875秒・20.360秒・29.453秒（平均23.563秒）。圧縮率はデータ内容、所要時間は無線環境に依存する。圧縮・SD読出し・SWD/BLE・PC復元保存を含む時間で、SD確定保存と接続準備は除く。

さらに14123～14150のCSV全文26件（欠番14127・14149を除外）を検証用RLOGへ格納して実機転送し、元CSV全文の復元・保存・全バイト/SHA-256一致を確認した。これは実走行時のSD binそのものの試験ではない。

現行の実装と測定条件は `D:/robotrace/STLink_bluetooth/docs/sd-log-column-transfer.md`、26件の検証は同フォルダーの `sd-log-series-roundtrip.md`、両機器接続時の結果は `sd-log-both-connected.md` に記録した。通常ファームの全書き込み・読出し照合と起動、左右PWM/Fault=0、CPU実行中も確認済み。検証専用フックは通常ソースに含めない。

従来v2の測定履歴は3,000,000 B、73.781秒、約40.7 kB/秒。実走行終了経路・無線距離を変えた試験は未実施。
