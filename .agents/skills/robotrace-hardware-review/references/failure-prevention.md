# 形状・軸・センサー取得の注意点

## 座標と資料

- STEP外形はトポロジーのVERTEX_POINTを使い、面原点/曲線制御点を混ぜない。軸中心はCIRCLE配置の同軸性と既知寸法で照合する。設計版と実機の一致を独立に確認する。[形状参照](../../../../doc/失敗事例/2026-10-12-geometry-source-preflight.md)
- KiCad部品はValueだけでなくReference・library ID・footprint回転で探す。BMI088はメイン基板U8、libraryはrobocon:BMI088、Valueは`~`。基板→機体変換と出典SHAを残す。回帰で求めたIMU位置や経験トレッドを寸法へ転記しない。
- 生軸→符号→校正→回転中心補正→利用側を追う。確認済みの前方+YからX/Zを推定しない。位置補正を含む旧Yログを列ごと単純反転しない。[Y符号](../../../../doc/失敗事例/2026-10-11-bmi088-forward-y-sign.md)

## IMUと取得経路

- BMI088はBMI088/IMUの`.c/.h`、main.c、iocを照合する。SPI速度、reset待機、加速度読出しダミー、電源/ODR/帯域/レンジ、通信・ID・設定読戻しを確認する。GYRO_BANDWIDTHの読出専用bitを不一致としない。設定意図・実レジスタ・実取得成功を別々に報告する。
- 正負加速、CW/CCW定常旋回、正負角加速度の合成入力で軸・向心/接線補正・LPF残差を検査する。合成試験で実配線や光学応答を確認済みとしない。
- ADC/LED変更はioc・回路・タイマー/DMA/割り込み優先度・取得→平均→公開→制御を追う。4スロット各位置の周期欠測を100周期以上続け、公開回数下限、期限切れ、電源世代、OFF/ON、重複ONを検査する。取得成功だけで公開継続を保証しない。
- 取得2サンプル×ON/OFF、安定待ち、公開フレームを実ソースと合わせる。更新未完のvalidSamples=0ではstale=0/gap=0を正常としない。無欠測のraw/正規化/PID回帰も維持する。[周期欠測](../../../../doc/失敗事例/2026-10-28-path-sensor-cadence-prevents-recovery.md)

実機の静止取得比較では[ST-Link手順](../../robotrace-flash-debug/references/codex-stlink-cli-debug.md)を使う。GDB直接callの禁止や終了時復元は同手順に集約する。
