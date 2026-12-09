#include "feature/imu_capture/imu_capture.hpp"

#include <zephyr/irq.h>

namespace bb {

void imu_capture::init() {
  const unsigned int key = irq_lock();
  imu_write_ = 0;
  context_write_ = 0;
  capture_dropped_ = 0;
  state_ = state::IDLE;
  irq_unlock(key);
}

bool imu_capture::start() {
  bool accepted = false;
  const unsigned int key = irq_lock();
  // COMPLETE はダンプ待ち・ダンプ中でバッファを読出し中のため受理しない。
  if (state_ == state::IDLE) {
    imu_write_ = 0;
    context_write_ = 0;
    capture_dropped_ = 0;
    state_ = state::CAPTURING;
    accepted = true;
  }
  irq_unlock(key);
  return accepted;
}

void imu_capture::stop() {
  const unsigned int key = irq_lock();
  if (state_ == state::CAPTURING) state_ = state::IDLE;
  irq_unlock(key);
}

int16_t imu_capture::quantize(float v, float scale) {
  float x = v * scale;
  x = x > 32767.0F ? 32767.0F : x;
  x = x < -32768.0F ? -32768.0F : x;
  const float rounded = x >= 0.0F ? x + 0.5F : x - 0.5F;
  return static_cast<int16_t>(rounded);
}

void imu_capture::push_imu(const lsm6dso_fifo::sample& s) {
  const unsigned int key = irq_lock();
  if (state_ != state::CAPTURING) {
    irq_unlock(key);
    return;
  }
  if (imu_write_ >= IMU_CAPACITY) {
    ++capture_dropped_;
  } else {
    for (int i = 0; i < 3; ++i) {
      imu_values_[imu_write_][i] = s.accel_lsb[i];
      imu_values_[imu_write_][i + 3] = s.gyro_lsb[i];
    }
    imu_flags_[imu_write_] = static_cast<uint8_t>(s.flags);
    ++imu_write_;
    if (imu_write_ >= TARGET_IMU_SAMPLES) state_ = state::COMPLETE;
  }
  irq_unlock(key);
}

void imu_capture::push_context(const context_input& in) {
  const unsigned int key = irq_lock();
  if (state_ != state::CAPTURING) {
    irq_unlock(key);
    return;
  }
  if (context_write_ >= CONTEXT_CAPACITY) {
    ++capture_dropped_;
  } else {
    context_row& r = contexts_[context_write_];
    for (int i = 0; i < 3; ++i) {
      r.wheel_rate_cradps[i] = quantize(in.wheel_rate[i], 100.0F);
      r.motor_cmd_e4[i] = quantize(in.motor_cmd[i], 10000.0F);
      r.euler_mrad[i] = quantize(in.euler[i], 1000.0F);
    }
    ++context_write_;
  }
  irq_unlock(key);
}

imu_capture::state imu_capture::get_state() {
  return state_;
}

imu_capture::stats imu_capture::get_stats() {
  stats s{};
  const unsigned int key = irq_lock();
  s.imu_written = imu_write_;
  s.context_written = context_write_;
  s.capture_dropped = capture_dropped_;
  irq_unlock(key);
  return s;
}

void imu_capture::finish_dump() {
  const unsigned int key = irq_lock();
  if (state_ == state::COMPLETE) state_ = state::IDLE;
  irq_unlock(key);
}

uint16_t imu_capture::imu_count() {
  return imu_write_;
}

uint16_t imu_capture::context_count() {
  return context_write_;
}

void imu_capture::imu_at(uint16_t index, int16_t out[6]) {
  if (out == nullptr) return;
  const unsigned int key = irq_lock();
  if (index < imu_write_) {
    for (int i = 0; i < 6; ++i) out[i] = imu_values_[index][i];
  } else {
    for (int i = 0; i < 6; ++i) out[i] = 0;
  }
  irq_unlock(key);
}

uint8_t imu_capture::imu_flags_at(uint16_t index) {
  uint8_t flags = 0;
  const unsigned int key = irq_lock();
  if (index < imu_write_) flags = imu_flags_[index];
  irq_unlock(key);
  return flags;
}

imu_capture::context_row imu_capture::context_at(uint16_t index) {
  context_row r{};
  const unsigned int key = irq_lock();
  if (index < context_write_) r = contexts_[index];
  irq_unlock(key);
  return r;
}

}  // namespace bb
