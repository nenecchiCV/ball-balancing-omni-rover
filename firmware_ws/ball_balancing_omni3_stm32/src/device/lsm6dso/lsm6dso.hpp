#pragma once

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>

#include <cstdint>

#include "common/imu_sample/imu_sample.hpp"
#include "common/lsm6dso_fifo/lsm6dso_fifo.hpp"
#include "common/vector_math/vector_math.hpp"

namespace bb {

// LSM6DSOX IMU（static class）。Zephyr sensor ドライバは ODR/レンジ初期化に
// 使い、FIFO は本クラス内の直接 I2C アクセスで排出する（FR-19）。
class lsm6dso {
 public:
  lsm6dso() = delete;

  struct config {
    const struct device* dev = nullptr;
    struct i2c_dt_spec i2c = {};
    // 実装向きで確定する軸写像（hardware_config.md 参照）。
    mat33 accel_axis_map = {
        {{1.0F, 0.0F, 0.0F}, {0.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 1.0F}}};
    mat33 gyro_axis_map = {
        {{1.0F, 0.0F, 0.0F}, {0.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 1.0F}}};
    // 内蔵 LPF（#21）を有効化する。false でプリフィルタ波形の計測用に
    // フィルタ設定をスキップする（lsm6dso.md「内蔵フィルタ」参照）。
    bool enable_builtin_filters = true;
  };

  using sample = imu_sample;
  using fifo_sample = lsm6dso_fifo::sample;

  struct fifo_span {
    fifo_sample* data = nullptr;
    uint16_t capacity = 0;
  };

  struct fifo_stats {
    uint32_t fifo_overflow = 0;
    uint32_t fifo_dropped = 0;
    uint32_t tag_error = 0;
    uint32_t sequence_error = 0;
    uint32_t unexpected_tag = 0;
    uint32_t i2c_error = 0;
    uint32_t queue_dropped = 0;
  };

  static bool init(const config& cfg);
  static void start();
  static sample read();
  static sample convert_latest(const fifo_sample& s);
  static uint16_t read_fifo(const fifo_span& out);
  static fifo_stats get_fifo_stats();

  // FIFO 排出スレッド本体から呼ぶ内部サービス。上位層は呼ばない。
  static void service_fifo();

 private:
  static constexpr uint16_t QUEUE_CAPACITY = 64;
  // 最新値の鮮度上限。排出周期 2 ms・制御周期 5 ms に対し十分長く、
  // FIFO 排出が止まった場合は read() を valid=false にする。
  static constexpr uint32_t LATEST_STALE_MS = 50;

  static bool write_reg(uint8_t reg, uint8_t value);
  static bool read_regs(uint8_t reg, uint8_t* data, uint16_t len);
  static bool modify_reg(uint8_t reg, uint8_t set_mask, uint8_t clear_mask);
  static bool configure_fifo();
  static bool configure_filters();
  static void push_fifo_sample(fifo_sample& s);

  static inline const struct device* dev_ = nullptr;
  static inline struct i2c_dt_spec i2c_ = {};
  static inline mat33 accel_axis_map_{};
  static inline mat33 gyro_axis_map_{};

  static inline lsm6dso_fifo::decoder decoder_{};
  static inline fifo_sample queue_[QUEUE_CAPACITY] = {};
  static inline volatile uint32_t queue_read_ = 0;
  static inline volatile uint32_t queue_write_ = 0;
  static inline fifo_sample latest_{};
  static inline volatile uint32_t latest_uptime_ms_ = 0;
  static inline volatile bool latest_valid_ = false;
  static inline volatile bool queue_drop_pending_ = false;
  static inline volatile uint32_t i2c_error_count_ = 0;
  static inline volatile uint32_t queue_dropped_count_ = 0;
  static inline bool enable_filters_ = true;
  static inline bool started_ = false;
};

}  // namespace bb
