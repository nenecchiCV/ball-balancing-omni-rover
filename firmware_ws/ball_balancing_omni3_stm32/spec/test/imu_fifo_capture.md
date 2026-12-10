# IMU FIFO 振動キャプチャ仕様

FR-19/FR-20 のキャプチャ取得手順・ダンプ形式・合否基準を定義する。本キャプチャは実機ソフト（`bb` shell）の機能であり、`tests/onboard` の `test` コマンド体系とは別に実行する。

## 実行手順

1. 実機ソフトを書き込み、USART2（115200 8N1）の shell を開く。
2. 必要に応じて `bb start` またはリンクから倒立動作を開始する。
3. `bb imucap start` を実行する。`state=capturing` が返れば取得を開始している。取得中・ダンプ待ち・ダンプ中は `imucap busy` を返して拒否し、進行中のキャプチャを保護する。
4. 約 4 s 後にダンプスレッドが debug UART へテキスト CSV を自動送出する。送出はデータ量に応じて数十秒かかる。
5. `bb imucap` で状態、`bb status` で `overrun`・最大実行時間を確認する。

## テキスト CSV ダンプ形式

行形式は次の通り。`t_us` はキャプチャ内で単調増加するマイクロ秒時刻で、IMU 行は ODR 833.333333 Hz から再構成した推定時刻を使う。`seq` は 0 起算連番、IMU 行の `ctx_seq` は現版では関連付けを行わず常に `-1` とする（時刻整列は `t_us` を使う）。IMU 生値はセンサレジスタの int16 LSB、コンテキスト値は SI 単位の float として出力する。なお IMU 生値は #21 の内蔵 LPF 適用後のデータであり、プリフィルタ波形が必要な場合は `lsm6dso::config` の `enable_builtin_filters = false` でフィルタ設定をスキップしたビルドを一時適用して取得する。

```text
bbimu,begin,version=1,imu_odr_hz=833.333333,context_rate_hz=200
bbimu,meta,accel_scale_mps2_per_lsb=<float>
bbimu,meta,gyro_scale_radps_per_lsb=<float>
imu,<t_us>,<seq>,<ax_lsb>,<ay_lsb>,<az_lsb>,<gx_lsb>,<gy_lsb>,<gz_lsb>,<flags>,<ctx_seq>
ctx,<t_us>,<seq>,<wheel_rate0_radps>,<wheel_rate1_radps>,<wheel_rate2_radps>,<motor_cmd0>,<motor_cmd1>,<motor_cmd2>,<roll_rad>,<pitch_rad>,<yaw_rad>
bbimu,end,samples=<n>,fifo_overflow=<n>,fifo_dropped=<n>,control_overrun=<n>,i2c_error=<n>
```

- `wheel_rateN_radps`: ホイール N の 5 ms 窓計測輪速 [rad/s]
- `motor_cmdN`: 内側車輪サーボが出力した符号付き duty [-1..1]。正は正転側 PWM
- `roll_rad`/`pitch_rad`/`yaw_rad`: `state_estimator` のオイラー角 [rad]
- `imu` 行をすべて出力した後に `ctx` 行を出力する。行間の時間対応は `t_us` で行う

### flags ビット定義

`flags` は符号なし整数で出力し、ビットは次の通り割り当てる。通常の有効サンプルは 0 となる。

| bit | 名称 | 意味 |
|---|---|---|
| 0 | `GAP` | 直前サンプルとのタイムスタンプ不連続から欠落スロットを推定した |
| 1 | `FIFO_OVERFLOW` | このサンプル以前に FIFO overrun を検出した |
| 2 | `TAG_ERROR` | tag parity 異常、未定義 tag、または不完全な slot を検出した |
| 3 | `RESYNC` | FIFO デコーダ初期化・再同期後の最初のサンプルである |
| 4 | `QUEUE_DROP` | device 内部リングまたはキャプチャバッファでドロップが発生した |

`fifo_dropped` はタイムスタンプ不連続から推定した欠落スロット数と不完全 slot/内部リング溢れの合計である。`control_overrun` と `i2c_error` はキャプチャ開始時から完了時までの増分を出力する。

## I2C 帯域評価

LSM6DSOX の FIFO は 1 slot あたり gyro・accel・timestamp の 3 word（各 7 B、計 21 B）を生成する。833.333 Hz ではペイロードだけで 17.5 kB/s、ACK 込みで約 157.5 kbps となる。2 ms 周期排出の status 読出しと transaction overhead を加えても、1 MHz I2C では帯域占有率は約 2 割に収まる。100 kHz ではペイロードだけで帯域を超え、400 kHz でも低優先度スレッドの占有時間が長い。実装は LSM6DSOX の Fast-mode Plus 対応を利用して I2C1 を 1 MHz とし、FIFO 排出を制御スレッドから分離する。

Adafruit ブレイクアウトの 10 kΩ プルアップと実配線容量に対する立上がり時間は未計測であり、実機では I2C エラー率と波形を確認する。波形が規格外なら外付けプルアップ強化または 400 kHz への降格を検討する。

## 合否基準

- `bbimu,end` の `samples` が 4 s 相当（概ね 3333 サンプル以上）となり、`fifo_overflow=0`、`fifo_dropped=0`、`i2c_error=0` である。
- `control_overrun=0` であり、`bb status` の制御オーバーランもキャプチャ前後で増えていない。
- `t_us` と `seq` が単調増加し、IMU 生値が振動波形として記録されている。
