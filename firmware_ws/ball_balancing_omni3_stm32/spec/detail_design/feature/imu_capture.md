# imu_capture

高レート振動キャプチャの静的 RAM バッファと状態管理（FR-20）。Zephyr 非依存の純粋ロジックとし、shell 連携・UART ダンプは `robot_application` が担当する。

## 公開型

```cpp
enum class state : uint8_t { idle, capturing, complete };
struct context_input {
    vec3 wheel_rate;  // rad/s
    vec3 motor_cmd;   // duty -1..1
    vec3 euler;       // rad
};
struct context_row {
    int16_t wheel_rate_cradps[3];  // 0.01 rad/s
    int16_t motor_cmd_e4[3];       // 1e-4 duty
    int16_t euler_mrad[3];         // 1e-3 rad
};
struct stats {
    uint32_t imu_written;
    uint32_t context_written;
    uint32_t capture_dropped;
};
```

## 公開関数

- `static void init()` — 状態・カウンタ・書込み index を初期化する。バッファ内容はゼロ初期化に依存し、毎回の消去は行わない。
- `static bool start()` — `IDLE` から `CAPTURING` へ遷移し、書込み index とカウンタをリセットする。`CAPTURING` 中と、ダンプ待ち・ダンプ中の `COMPLETE` では false を返し、読出し中のバッファを保持する。ダンプ完了時の `finish_dump()` で `IDLE` へ戻った後に再取得できる。
- `static void stop()` — 取得を中断して `IDLE` へ戻す。自動ダンプは行わない。
- `static void push_imu(const lsm6dso_fifo::sample&)` — `CAPTURING` 中、生 6 軸 int16 と flags を静的リングへ追加する。4 s 相当のサンプル数へ達したら `COMPLETE` にする。
- `static void push_context(const context_input&)` — `CAPTURING` 中、200 Hz コンテキストを固定小数点へ量子化して静的リングへ追加する。
- `static state get_state()` / `static stats get_stats()` — shell・ダンプスレッド用の状態参照。
- `static void finish_dump()` — ダンプスレッドが送出完了後に呼び、`COMPLETE` から `IDLE` へ戻す。
- `static uint16_t imu_count()` / `context_count()`、`*_at(index)` — ダンプ整形用の読出し。`COMPLETE` 後もバッファを保持する。

## 内部状態

- IMU バッファ: `int16_t[IMU_CAPACITY][6]` + `uint8_t flags[IMU_CAPACITY]`。`IMU_CAPACITY=3340` で 833.333 Hz × 4 s（約 3333 サンプル）を格納する。容量超過は上書きせず `capture_dropped` へ計数する。
- コンテキストバッファ: `context_row[CONTEXT_CAPACITY]`、`CONTEXT_CAPACITY=800`。輪速 0.01 rad/s、duty 1e-4、姿勢 1 mrad の固定小数点で保持し、RAM を約 14.4 KB に抑える。
- 上記 2 バッファと flags を合わせた静的 RAM は約 58 KB。動的確保・上書きは行わない。

## 時刻・関連付け

時刻はバッファへ保存せず、ダンプ時に IMU は `seq × 1200 us`、コンテキストは `seq × 5000 us` として再構成する。IMU 行の `ctx_seq` は常に -1 とし、Issue #16 側が `t_us` で整列する。

## MATLAB との対応・適応事項

MATLAB オフライン解析が要求するテキスト CSV に必要な情報だけを保持する。IMU は生 LSB を保持し、コンテキストのみ固定小数点から float へ復元して出力する。
