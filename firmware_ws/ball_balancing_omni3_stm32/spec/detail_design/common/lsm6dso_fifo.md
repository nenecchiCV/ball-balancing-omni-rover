# lsm6dso_fifo

LSM6DSO/LSM6DSOX FIFO ワード列の純粋デコーダ（FR-19）。Zephyr・I2C に依存せず、タグ検査、little-endian 変換、同一 `TAG_CNT` の gyro/accel/timestamp pairing、タイムスタンプ不連続検出を行う。ホスト単体テスト対象。

## 公開型

```cpp
struct sample {
    int16_t accel_lsb[3];
    int16_t gyro_lsb[3];
    uint32_t timestamp_ticks;  // 25 us/tick
    uint16_t flags;
};
struct stats {
    uint32_t fifo_overflow;
    uint32_t fifo_dropped;
    uint32_t tag_error;
    uint32_t sequence_error;
    uint32_t unexpected_tag;
};
class decoder;
```

`flags` のビット定義は `spec/test/imu_fifo_capture.md` と共通で、`GAP`/`FIFO_OVERFLOW`/`TAG_ERROR`/`RESYNC`/`QUEUE_DROP` を持つ。`QUEUE_DROP` は device 層が付与する。

## 公開関数

- `void reset()` — slot 状態とタイムスタンプ履歴を初期化し、次の有効サンプルへ `RESYNC` を付ける。
- `void note_overflow()` — FIFO overrun 検出を記録し、次の有効サンプルへ `FIFO_OVERFLOW` を付ける。
- `bool push_word(const uint8_t word[7], sample* out)` — FIFO ワード（tag + 6 B data）を 1 個入力する。同一 `TAG_CNT` の gyro/accel/timestamp が揃ったとき true を返し `out` へ格納する。
- `stats get_stats() const` — デコーダ内カウンタを返す。

## 処理詳細

- tag byte は bit7..3 が sensor tag、bit2..1 が `TAG_CNT`、bit0 が parity。全 1 ビット数が偶数のワードを正常とし、不一致は `tag_error` に計数して次サンプルへ `TAG_ERROR` を付けたうえで復号を続ける（下記の適応事項）。
- gyro `0x01`、accel `0x02`、timestamp `0x04` を対象とし、それ以外は `unexpected_tag` に計数して読み捨てる。
- 6 B data は little-endian とし、gyro/accel は X/Y/Z の int16、timestamp は下位 4 B の uint32 として復号する。
- `TAG_CNT` ごとに gyro/accel/timestamp の到着ビットを保持し、3 種類が揃った時点で 1 サンプルを出力する。順序には依存しない。
- timestamp は 25 us/tick・833.333 Hz では 48 tick/slot とし、差分が 1 slot を超える場合は `(delta+24)/48-1` を欠落推定数として `fifo_dropped` に加算し、`GAP` を付ける。逆方向・ゼロ差分は `sequence_error` に計数する。
- 同一 slot 内の重複到着や未完了 slot の置換は `tag_error`/`fifo_dropped` に計数し、次サンプルへ `TAG_ERROR` を付ける。

## MATLAB との対応・適応事項

MATLAB 側解析は復号済みの int16 生値と時刻だけを使う。フィルタリング・単位換算・軸写像は本コンポーネントでは行わず `device/lsm6dso` 以降で行う。

parity の極性（偶数/奇数）はデータシート上で明記がなく、実機で未確認である。parity 不一致を破棄条件にすると、極性が逆だった場合に全ワードが破棄され制御用 IMU 経路が失われるため、不一致は診断扱いとする。破損ワードは sensor 種別・`TAG_CNT` pairing・timestamp 連続性の検査で検出する。実機キャプチャで `tag_error` が全ワードに対して計上される場合は、極性を反転して本扱いを見直す。
