#pragma once

#include <cstdint>

// LSM6DSO/LSM6DSOX FIFO ワード列の純粋デコーダ（FR-19）。
// Zephyr 非依存でホスト単体テスト可能とする。
namespace bb::lsm6dso_fifo {

constexpr uint8_t TAG_GYRO_NC = 0x01;
constexpr uint8_t TAG_ACCEL_NC = 0x02;
constexpr uint8_t TAG_TIMESTAMP = 0x04;

constexpr uint32_t TIMESTAMP_TICK_US = 25;
// 833.333 Hz の nominal slot 周期 1.2 ms = 48 × 25 us。
constexpr uint32_t SLOT_PERIOD_TICKS = 48;

constexpr uint16_t FLAG_GAP = 1U << 0U;
constexpr uint16_t FLAG_FIFO_OVERFLOW = 1U << 1U;
constexpr uint16_t FLAG_TAG_ERROR = 1U << 2U;
constexpr uint16_t FLAG_RESYNC = 1U << 3U;
constexpr uint16_t FLAG_QUEUE_DROP = 1U << 4U;

struct sample {
  int16_t accel_lsb[3] = {};
  int16_t gyro_lsb[3] = {};
  uint32_t timestamp_ticks = 0;
  uint16_t flags = 0;
};

struct stats {
  uint32_t fifo_overflow = 0;
  uint32_t fifo_dropped = 0;
  uint32_t tag_error = 0;
  uint32_t sequence_error = 0;
  uint32_t unexpected_tag = 0;
};

class decoder {
 public:
  decoder() = default;

  void reset();
  void note_overflow();
  // FIFO ワード（tag + data 6 B）を 1 個入力する。gyro/accel/timestamp が
  // 同一 TAG_CNT で揃ったとき true を返し out へ格納する。
  bool push_word(const uint8_t* word, sample* out);
  [[nodiscard]] stats get_stats() const {
    return stats_;
  }

 private:
  struct slot_state {
    int16_t accel[3] = {};
    int16_t gyro[3] = {};
    uint32_t timestamp = 0;
    uint8_t mask = 0;
  };

  static int16_t read_i16(const uint8_t* p);
  void note_incomplete(slot_state& slot);

  slot_state slots_[4] = {};
  stats stats_{};
  uint32_t last_timestamp_ = 0;
  bool has_last_timestamp_ = false;
  bool overflow_pending_ = false;
  bool tag_error_pending_ = false;
  bool resync_pending_ = true;
};

}  // namespace bb::lsm6dso_fifo
