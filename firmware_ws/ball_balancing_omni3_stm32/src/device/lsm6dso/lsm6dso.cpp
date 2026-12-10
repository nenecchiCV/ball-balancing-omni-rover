#include "device/lsm6dso/lsm6dso.hpp"

#include <math.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

namespace bb {

namespace {

// LSM6DSO/LSM6DSOX レジスタ（stmemsc lsm6dso_reg.h の必要部）。
constexpr uint8_t REG_WHO_AM_I = 0x0F;
constexpr uint8_t REG_CTRL1_XL = 0x10;
constexpr uint8_t REG_CTRL3_C = 0x12;
constexpr uint8_t REG_CTRL4_C = 0x13;
constexpr uint8_t REG_CTRL6_C = 0x15;
constexpr uint8_t REG_CTRL8_XL = 0x17;
constexpr uint8_t REG_CTRL10_C = 0x19;
constexpr uint8_t REG_FIFO_CTRL3 = 0x09;
constexpr uint8_t REG_FIFO_CTRL4 = 0x0A;
constexpr uint8_t REG_FIFO_STATUS1 = 0x3A;
constexpr uint8_t REG_TIMESTAMP2 = 0x42;
constexpr uint8_t REG_FIFO_DATA_OUT_TAG = 0x78;

constexpr uint8_t WHO_AM_I_VALUE = 0x6C;
constexpr uint8_t CTRL3_IF_INC = 0x04;
constexpr uint8_t CTRL3_BDU = 0x40;
constexpr uint8_t CTRL10_TIMESTAMP_EN = 0x20;
constexpr uint8_t TIMESTAMP_RESET_VALUE = 0xAA;
constexpr uint8_t FIFO_CTRL3_BDR_833_BOTH = 0x77;
constexpr uint8_t FIFO_CTRL4_TS_DEC1 = 0x40;
constexpr uint8_t FIFO_CTRL4_STREAM_MODE = 0x06;
constexpr uint8_t FIFO_STATUS2_OVR_LATCHED = 0x08;
constexpr uint8_t CTRL1_XL_LPF2_XL_EN = 0x02;
constexpr uint8_t CTRL4_C_LPF1_SEL_G = 0x02;
constexpr uint8_t CTRL6_C_FTYPE_MASK = 0x07;
constexpr uint8_t CTRL6_C_FTYPE_97HZ = 0x04;
constexpr uint8_t CTRL8_XL_HPCF_XL_MASK = 0xE0;
constexpr uint8_t CTRL8_XL_HPCF_XL_ODR20 = 0x40;
// LPF2（fc ≒ 41.7 Hz）の整定時間 10τ 強。フィルタ有効化から FIFO 流開始
// までに挿み、未整定の出力が FIFO へ残らないようにする。
constexpr uint32_t FILTER_SETTLE_MS = 40;
constexpr uint16_t FIFO_MAX_WORDS = 512;
constexpr uint16_t BURST_WORDS = 20;
constexpr uint16_t WORD_SIZE = 7;
constexpr float ACCEL_SCALE_MPS2_PER_LSB = 0.000122F * 9.80665F;
constexpr float GYRO_SCALE_RADPS_PER_LSB =
    0.070F * (3.14159265358979F / 180.0F);

// NOLINTBEGIN: Zephyr の K_SEM_DEFINE / K_THREAD_DEFINE マクロ内部の
// グローバル変数・初期化子に由来する警告
K_SEM_DEFINE(fifo_start_sem, 0, 1);
// NOLINTEND

void fifo_thread_entry_cb(void* a, void* b, void* c) {
  ARG_UNUSED(a);
  ARG_UNUSED(b);
  ARG_UNUSED(c);
  (void)k_sem_take(&fifo_start_sem, K_FOREVER);
  for (;;) {
    lsm6dso::service_fifo();
    (void)k_msleep(2);
  }
}

// NOLINTNEXTLINE: スレッドオブジェクト・スタックの静的生成。
K_THREAD_DEFINE(imu_fifo_thread, 1536, fifo_thread_entry_cb, NULL, NULL, NULL,
                K_PRIO_PREEMPT(6), 0, 0);

}  // namespace

bool lsm6dso::write_reg(uint8_t reg, uint8_t value) {
  const uint8_t buf[2] = {reg, value};
  return i2c_write_dt(&i2c_, buf, sizeof(buf)) == 0;
}

bool lsm6dso::read_regs(uint8_t reg, uint8_t* data, uint16_t len) {
  return i2c_burst_read_dt(&i2c_, reg, data, len) == 0;
}

bool lsm6dso::modify_reg(uint8_t reg, uint8_t set_mask, uint8_t clear_mask) {
  uint8_t v = 0;
  if (!read_regs(reg, &v, 1)) return false;
  v = static_cast<uint8_t>((v & ~clear_mask) | set_mask);
  return write_reg(reg, v);
}

bool lsm6dso::configure_fifo() {
  uint8_t who = 0;
  if (!read_regs(REG_WHO_AM_I, &who, 1) || who != WHO_AM_I_VALUE) return false;
  if (!modify_reg(REG_CTRL3_C, CTRL3_IF_INC | CTRL3_BDU, 0)) return false;
  // timestamp counter reset は TIMESTAMP2 への AAh 書込み。
  if (!write_reg(REG_TIMESTAMP2, TIMESTAMP_RESET_VALUE)) return false;
  if (!modify_reg(REG_CTRL10_C, CTRL10_TIMESTAMP_EN, 0)) return false;
  // 内蔵 LPF を FIFO batch 開始前に有効化し、整定待機後に FIFO を開始する
  // （#21）。振動計測用途では enable_builtin_filters=false で無効化できる。
  if (enable_filters_) {
    if (!configure_filters()) return false;
    k_msleep(FILTER_SETTLE_MS);
  }
  // accel/gyro とも 833 Hz batch。continuous mode 投入前に bypass で FIFO を
  // クリアし、timestamp は各 slot（decimation=1）へ記録する。
  if (!write_reg(REG_FIFO_CTRL3, FIFO_CTRL3_BDR_833_BOTH)) return false;
  if (!write_reg(REG_FIFO_CTRL4, FIFO_CTRL4_TS_DEC1)) return false;
  k_msleep(1);
  return write_reg(REG_FIFO_CTRL4, FIFO_CTRL4_TS_DEC1 | FIFO_CTRL4_STREAM_MODE);
}

bool lsm6dso::configure_filters() {
  // accel: LPF2_XL_EN=1・HPCF_XL=ODR/20（ODR 833 Hz 時 ≒41.7 Hz）。
  // gyro: LPF1_SEL_G=1・FTYPE=100（ODR 833 Hz 時 ≒96.6 Hz）。
  // accel のカットオフは閉ループ回帰（rev2 hold、G-02）で ODR/45
  // （≒18.5 Hz）が等速ドリフトを引き起こしたため、回帰合格を確認した
  // ODR/20 とした。gyro も 49.4 Hz（FTYPE=101）で悪化が報告されたため
  // 96.6 Hz とする（PR #33 レビュー対応）。
  // 書込み後に設定ビットを読み戻して検証する。
  if (!modify_reg(REG_CTRL8_XL, CTRL8_XL_HPCF_XL_ODR20,
                  CTRL8_XL_HPCF_XL_MASK)) {
    return false;
  }
  if (!modify_reg(REG_CTRL1_XL, CTRL1_XL_LPF2_XL_EN, 0)) return false;
  if (!modify_reg(REG_CTRL4_C, CTRL4_C_LPF1_SEL_G, 0)) return false;
  if (!modify_reg(REG_CTRL6_C, CTRL6_C_FTYPE_97HZ, CTRL6_C_FTYPE_MASK)) {
    return false;
  }
  uint8_t v8 = 0;
  uint8_t v1 = 0;
  uint8_t v4 = 0;
  uint8_t v6 = 0;
  if (!read_regs(REG_CTRL8_XL, &v8, 1) || !read_regs(REG_CTRL1_XL, &v1, 1) ||
      !read_regs(REG_CTRL4_C, &v4, 1) || !read_regs(REG_CTRL6_C, &v6, 1)) {
    return false;
  }
  return ((v8 & CTRL8_XL_HPCF_XL_MASK) == CTRL8_XL_HPCF_XL_ODR20) &&
         ((v1 & CTRL1_XL_LPF2_XL_EN) == CTRL1_XL_LPF2_XL_EN) &&
         ((v4 & CTRL4_C_LPF1_SEL_G) == CTRL4_C_LPF1_SEL_G) &&
         ((v6 & CTRL6_C_FTYPE_MASK) == CTRL6_C_FTYPE_97HZ);
}

bool lsm6dso::init(const config& cfg) {
  dev_ = cfg.dev;
  i2c_ = cfg.i2c;
  accel_axis_map_ = cfg.accel_axis_map;
  gyro_axis_map_ = cfg.gyro_axis_map;
  enable_filters_ = cfg.enable_builtin_filters;
  latest_valid_ = false;
  queue_drop_pending_ = false;
  i2c_error_count_ = 0;
  queue_dropped_count_ = 0;
  const unsigned int key = irq_lock();
  queue_read_ = 0;
  queue_write_ = 0;
  irq_unlock(key);
  decoder_.reset();
  if (!device_is_ready(dev_) || !i2c_is_ready_dt(&i2c_)) return false;
  const bool ok = configure_fifo();
  if (!ok) ++i2c_error_count_;
  return ok;
}

void lsm6dso::start() {
  if (started_) return;
  started_ = true;
  k_sem_give(&fifo_start_sem);
}

void lsm6dso::push_fifo_sample(fifo_sample& s) {
  if (queue_drop_pending_) {
    s.flags |= lsm6dso_fifo::FLAG_QUEUE_DROP;
    queue_drop_pending_ = false;
  }
  const uint32_t now_ms = k_uptime_get_32();
  const unsigned int key = irq_lock();
  // 最新値はリングの空き状況にかかわらず更新する。read() のみを使う
  // 呼出し側（オンボードテスト等）がリングを消費しなくても固着しない。
  latest_ = s;
  latest_uptime_ms_ = now_ms;
  latest_valid_ = true;
  const uint32_t used = queue_write_ - queue_read_;
  if (used >= QUEUE_CAPACITY) {
    ++queue_dropped_count_;
    queue_drop_pending_ = true;
    irq_unlock(key);
    return;
  }
  queue_[queue_write_ % QUEUE_CAPACITY] = s;
  ++queue_write_;
  irq_unlock(key);
}

void lsm6dso::service_fifo() {
  uint8_t st[2] = {};
  if (!read_regs(REG_FIFO_STATUS1, st, sizeof(st))) {
    ++i2c_error_count_;
    return;
  }
  const uint16_t diff = static_cast<uint16_t>(
      st[0] | (static_cast<uint16_t>(st[1] & 0x03U) << 8U));
  if ((st[1] & FIFO_STATUS2_OVR_LATCHED) != 0) decoder_.note_overflow();
  uint16_t remaining = diff > FIFO_MAX_WORDS ? FIFO_MAX_WORDS : diff;
  uint8_t raw[BURST_WORDS * WORD_SIZE] = {};
  while (remaining > 0) {
    const uint16_t words = remaining > BURST_WORDS ? BURST_WORDS : remaining;
    const uint16_t len = static_cast<uint16_t>(words * WORD_SIZE);
    if (!read_regs(REG_FIFO_DATA_OUT_TAG, raw, len)) {
      ++i2c_error_count_;
      return;
    }
    for (uint16_t i = 0; i < words; ++i) {
      fifo_sample s{};
      if (decoder_.push_word(&raw[i * WORD_SIZE], &s)) push_fifo_sample(s);
    }
    remaining = static_cast<uint16_t>(remaining - words);
  }
}

lsm6dso::sample lsm6dso::convert_latest(const fifo_sample& s) {
  sample out{};
  const vec3 accel_sensor{
      static_cast<float>(s.accel_lsb[0]) * ACCEL_SCALE_MPS2_PER_LSB,
      static_cast<float>(s.accel_lsb[1]) * ACCEL_SCALE_MPS2_PER_LSB,
      static_cast<float>(s.accel_lsb[2]) * ACCEL_SCALE_MPS2_PER_LSB};
  const vec3 gyro_sensor{
      static_cast<float>(s.gyro_lsb[0]) * GYRO_SCALE_RADPS_PER_LSB,
      static_cast<float>(s.gyro_lsb[1]) * GYRO_SCALE_RADPS_PER_LSB,
      static_cast<float>(s.gyro_lsb[2]) * GYRO_SCALE_RADPS_PER_LSB};
  out.specific_force = mul(accel_axis_map_, accel_sensor);
  out.gyro = mul(gyro_axis_map_, gyro_sensor);
  out.valid = true;
  return out;
}

lsm6dso::sample lsm6dso::read() {
  fifo_sample s{};
  bool valid = false;
  uint32_t stamp_ms = 0;
  const unsigned int key = irq_lock();
  s = latest_;
  valid = latest_valid_;
  stamp_ms = latest_uptime_ms_;
  irq_unlock(key);
  if (!valid || k_uptime_get_32() - stamp_ms > LATEST_STALE_MS) {
    return sample{};
  }
  return convert_latest(s);
}

uint16_t lsm6dso::read_fifo(const fifo_span& out) {
  if (out.data == nullptr || out.capacity == 0) return 0;
  uint16_t count = 0;
  const unsigned int key = irq_lock();
  while (count < out.capacity && queue_read_ != queue_write_) {
    out.data[count] = queue_[queue_read_ % QUEUE_CAPACITY];
    ++queue_read_;
    ++count;
  }
  irq_unlock(key);
  return count;
}

lsm6dso::fifo_stats lsm6dso::get_fifo_stats() {
  fifo_stats s{};
  const lsm6dso_fifo::stats ds = decoder_.get_stats();
  s.fifo_overflow = ds.fifo_overflow;
  s.tag_error = ds.tag_error;
  s.sequence_error = ds.sequence_error;
  s.unexpected_tag = ds.unexpected_tag;
  const unsigned int key = irq_lock();
  s.i2c_error = i2c_error_count_;
  s.queue_dropped = queue_dropped_count_;
  irq_unlock(key);
  s.fifo_dropped = ds.fifo_dropped + s.queue_dropped;
  return s;
}

}  // namespace bb
