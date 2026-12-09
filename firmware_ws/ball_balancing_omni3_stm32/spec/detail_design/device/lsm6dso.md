# lsm6dso

LSM6DSOX IMU（static class、FR-19）。Zephyr sensor ドライバがレンジ・ODR を初期化した後、FIFO 制御だけは本クラスが直接 I2C レジスタアクセスで行う。直接アクセスは本コンポーネントに閉じ込め、上位層は復号済みサンプルのみを参照する。

## 公開型

```cpp
struct config {
    const struct device* dev;
    struct i2c_dt_spec i2c;
    mat33 accel_axis_map;
    mat33 gyro_axis_map;
};
using sample = imu_sample;
using fifo_sample = lsm6dso_fifo::sample;
struct fifo_span { fifo_sample* data; uint16_t capacity; };
struct fifo_stats {
    uint32_t fifo_overflow, fifo_dropped, tag_error;
    uint32_t sequence_error, unexpected_tag, i2c_error, queue_dropped;
};
```

## 公開関数

- `static bool init(const config&)` — sensor デバイスと I2C 準備を検査し、`WHO_AM_I` を直接読んで照合する。`CTRL3_C.IF_INC/BDU` を設定し、timestamp を有効化、FIFO を bypass でクリアした後、accel/gyro とも 833 Hz batch・timestamp decimation 1・continuous mode へ設定する。成功時 true。
- `static void start()` — FIFO 排出スレッドを開始する。スレッドは 2 ms 周期で `FIFO_STATUS1/2` を読み、ワード数分だけ `FIFO_DATA_OUT_TAG` から 7 B 倍数の連続バースト読出しを行い、`common/lsm6dso_fifo::decoder` へ入力する。
- `static sample read()` — FIFO 由来の最新サンプルを SI 単位へ換算し、加速度は `accel_axis_map`、角速度は `gyro_axis_map` で機体軸へ写像して返す。未取得時、または最新サンプルの取得から `LATEST_STALE_MS`（50 ms）を超えた場合（排出スレッド停止・I2C 連続失敗）は `valid=false`。
- `static uint16_t read_fifo(const fifo_span&)` — 前回呼出し以降に内部リングへ入った全サンプルを、呼出し側配列へ最大 `capacity` 件コピーして件数を返す。I2C アクセスは行わず、制御スレッドでは短いクリティカルコピーのみで済む。
- `static sample convert_latest(const fifo_sample&)` / `static fifo_stats get_fifo_stats()` — raw sample の単位・軸変換、診断カウンタ参照。

## FIFO 取得経路

```text
LSM6DSOX FIFO --(低優先度スレッド, I2C burst)--> decoder --> 内部リング(64 件) --> read_fifo() --> outer task
                                                           └--> latest cache --> read()
```

排出スレッドは `K_PRIO_PREEMPT(6)` の低優先度で、制御スレッド（main）より先に実行されない。内部リングが満杯なら最古サンプルではなく新規サンプルを捨て、`queue_dropped` と総合 `fifo_dropped` に記録し、次サンプルへ `QUEUE_DROP` を付ける。latest cache はリングの空きにかかわらず毎サンプル更新し、`read_fifo()` を呼ばず `read()` だけを使う呼出し側（オンボードテスト等）でも最新値を返す。I2C エラーは `i2c_error` に計数し、最新値を更新しない。

## I2C 帯域とクロック

FIFO は 1 slot あたり gyro/accel/timestamp の 3 word（21 B）を生成し、833.333 Hz で約 157.5 kbps（ACK 込み）となる。status 読出し・transaction overhead を含めると 100 kHz では成立せず、400 kHz では低優先度スレッドでも占有時間が大きい。本機の LSM6DSOX は Fast-mode Plus に対応するため、I2C1 を 1 MHz に設定し、占有率を約 2 割へ抑える。バーストは FIFO 出力レジスタの自動 wraparound（`0x7E` の次が `0x78`）を利用し、1 回の連続読出しで最大 20 word（140 B）を取得する。

プルアップ抵抗と配線容量に対する実波形は未検証であり、実機では I2C エラー率と波形を確認する（`spec/test/imu_fifo_capture.md`）。

## 内部状態

`dev_`/`i2c_`、軸写像行列、FIFO デコーダ、内部リング（64 件）、latest cache、診断カウンタ、排出スレッド開始セマフォ。

## MATLAB との対応・適応事項

`imuData` の読取りに相当する。従来の最新値読出しに加え、FR-20 のキャプチャと将来のデシメーションへ全サンプルを供給する。加速度感度は ±4 g 時 0.0011964113 m/s²/LSB、角速度感度は ±2000 dps 時 0.0012217305 rad/s/LSB とする。
