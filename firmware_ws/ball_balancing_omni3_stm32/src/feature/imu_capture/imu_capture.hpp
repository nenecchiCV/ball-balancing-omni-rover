#pragma once

#include <cstdint>

#include "common/lsm6dso_fifo/lsm6dso_fifo.hpp"
#include "common/vector_math/vector_math.hpp"

namespace bb {

// 高レート振動キャプチャの静的 RAM バッファ（FR-20、static class）。
// shell/UART を持たず、状態管理と固定小数点記録だけを担当する。
class imu_capture {
 public:
  imu_capture() = delete;

  enum class state : uint8_t { IDLE = 0, CAPTURING = 1, COMPLETE = 2 };

  struct context_input {
    vec3 wheel_rate{};
    vec3 motor_cmd{};
    vec3 euler{};
  };

  struct context_row {
    int16_t wheel_rate_cradps[3];
    int16_t motor_cmd_e4[3];
    int16_t euler_mrad[3];
  };

  struct stats {
    uint32_t imu_written = 0;
    uint32_t context_written = 0;
    uint32_t capture_dropped = 0;
  };

  static constexpr uint16_t IMU_CAPACITY = 3340;
  static constexpr uint16_t TARGET_IMU_SAMPLES = 3334;
  static constexpr uint16_t CONTEXT_CAPACITY = 800;

  static void init();
  static bool start();
  static void stop();
  static void push_imu(const lsm6dso_fifo::sample& s);
  static void push_context(const context_input& in);
  static state get_state();
  static stats get_stats();
  static void finish_dump();

  static uint16_t imu_count();
  static uint16_t context_count();
  static void imu_at(uint16_t index, int16_t out[6]);
  static uint8_t imu_flags_at(uint16_t index);
  static context_row context_at(uint16_t index);

 private:
  static int16_t quantize(float v, float scale);

  static inline int16_t imu_values_[IMU_CAPACITY][6] = {};
  static inline uint8_t imu_flags_[IMU_CAPACITY] = {};
  static inline context_row contexts_[CONTEXT_CAPACITY] = {};
  static inline volatile uint16_t imu_write_ = 0;
  static inline volatile uint16_t context_write_ = 0;
  static inline volatile uint32_t capture_dropped_ = 0;
  static inline volatile state state_ = state::IDLE;
};

}  // namespace bb
