# lsm6dso

LSM6DSOX IMU（static class、FR-19）。Zephyr sensor ドライバがレンジ・ODR を初期化した後、内蔵 LPF 設定と FIFO 制御は本クラスが直接 I2C レジスタアクセスで行う。直接アクセスは本コンポーネントに閉じ込め、上位層は復号済みサンプルのみを参照する。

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

- `static bool init(const config&)` — sensor デバイスと I2C 準備を検査し、`WHO_AM_I` を直接読んで照合する。`CTRL3_C.IF_INC/BDU` を設定し、timestamp を有効化、内蔵 LPF（下記「内蔵フィルタ」）を有効化して読み戻し検証した後、フィルタ整定待機（`FILTER_SETTLE_MS` = 40 ms）を挟んで FIFO を bypass でクリアし、accel/gyro とも 833 Hz batch・timestamp decimation 1・continuous mode へ設定する。成功時 true。レジスタ書込み・読み戻しのいずれかが失敗した場合は false。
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

## 内蔵フィルタ（#21）

構造共振・自励振動の高域成分が推定器へ混入するのを抑えるため、LSM6DSO のデジタル LPF を有効化する。重力方向観測に必要な帯域（<0.3 Hz）・倒立制御帯域（約 2 Hz）・床振動や自励の励振帯域（8〜30 Hz）に対し、構造共振の高域成分（>40 Hz）は十分離れており、その間にカットオフを置く。`configure_filters()` で設定し、書込みビットを読み戻して検証する。

| 信号 | フィルタ | レジスタ設定 | カットオフ（ODR 833 Hz 時） |
|---|---|---|---|
| accel | LPF2（LPF2_XL_EN=1） | `CTRL8_XL.HPCF_XL` = `010`（ODR/20） | ≒41.7 Hz |
| gyro | LPF1（LPF1_SEL_G=1） | `CTRL6_C.FTYPE` = `100` | ≒96.6 Hz |

設計上の判断:

- ODR は 833 Hz を維持する。1.667 kHz は制御・FIFO 排出との整合が取れないため、既存設計に合わせて 833 Hz を採る。
- カットオフは閉ループ回帰で決定する。rev2 モデルの `ballbotBenchmark` で accel ODR/45（≒18.5 Hz）は hold で等速ドリフトと G-02 不合格を、gyro FTYPE=101（≒49.4 Hz）も同様の悪化を示した。accel ODR/20（≒41.7 Hz）＋gyro FTYPE=100（≒96.6 Hz）は hold/stepX/cycle の全シナリオで合格し、フィルタ無効のベースラインと同等の性能を確認したため、この組合せとする（PR #33 レビュー対応）。
- accel LPF2 を通すと FIFO・出力レジスタの両方にフィルタ後データが載る。gyro の HPF は使わない（傾斜推定用のバイアス保持のため）。
- `FASTSETTL_MODE_XL` はパワーダウン復帰時専用のため使わず、有効化後 `FILTER_SETTLE_MS` = 40 ms（fc ≒41.7 Hz の 10τ 強）を待ってから FIFO を開始し、未整定出力がサンプルへ混入しないようにする。
- `config.enable_builtin_filters = false` でフィルタ設定全体をスキップできる。プリフィルタ波形の計測（タップ試験の比較取得等）では、同フラグを false にしたビルドを一時適用する。

群遅延と位相余裕への影響（#25 へ共有する評価値）:

- ST は内部フィルタの伝達関数を公開していないため、各段をカットオフ fc の 1 次 IIR 相当として見積もる。群遅延 ≒ 1/(2πfc): accel ≒3.8 ms、gyro ≒1.7 ms。
- 1.5 Hz（倒立極の代表周波数）での位相遅れ: accel atan(1.5/41.7) ≒ 2.1°、gyro atan(1.5/96.6) ≒ 0.9°、合計 ≒ 3.0°。実効次数が 2 次の場合はおよそ倍となるため、位相余裕の最終評価は #25 の開ループ解析と実機確認で決める。
- 高域減衰（1 次近似）: accel は 30 Hz で ≒ −1.8 dB、100 Hz で ≒ −8.3 dB、416 Hz（ナイキスト）で ≒ −20 dB、gyro は 416 Hz で ≒ −12.8 dB。閉ループ性能を阻害しない範囲で >40 Hz 帯域の構造共振・自励成分を内蔵フィルタ段で減衰させ、残分は推定器のロバスト性で吸収する方針。
- フォールバック: 位相遅れがなお許容できない場合は `HPCF_XL` = `001`（ODR/10 ≒ 83.3 Hz）への引上げ、または `enable_builtin_filters = false` による無効化を候補とする。HPCF_XL の変更は `CTRL8_XL_HPCF_XL_ODR20` の定数値のみで切替可能。

## I2C 帯域とクロック

FIFO は 1 slot あたり gyro/accel/timestamp の 3 word（21 B）を生成し、833.333 Hz で約 157.5 kbps（ACK 込み）となる。status 読出し・transaction overhead を含めると 100 kHz では成立せず、400 kHz では低優先度スレッドでも占有時間が大きい。本機の LSM6DSOX は Fast-mode Plus に対応するため、I2C1 を 1 MHz に設定し、占有率を約 2 割へ抑える。バーストは FIFO 出力レジスタの自動 wraparound（`0x7E` の次が `0x78`）を利用し、1 回の連続読出しで最大 20 word（140 B）を取得する。

プルアップ抵抗と配線容量に対する実波形は未検証であり、実機では I2C エラー率と波形を確認する（`spec/test/imu_fifo_capture.md`）。

## 内部状態

`dev_`/`i2c_`、軸写像行列、FIFO デコーダ、内部リング（64 件）、latest cache、診断カウンタ、排出スレッド開始セマフォ。

## MATLAB との対応・適応事項

`imuData` の読取りに相当する。従来の最新値読出しに加え、FR-20 のキャプチャと将来のデシメーションへ全サンプルを供給する。加速度感度は ±4 g 時 0.0011964113 m/s²/LSB、角速度感度は ±2000 dps 時 0.0012217305 rad/s/LSB とする。
