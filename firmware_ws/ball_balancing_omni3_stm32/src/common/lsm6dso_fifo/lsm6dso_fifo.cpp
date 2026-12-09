#include "common/lsm6dso_fifo/lsm6dso_fifo.hpp"

namespace bb::lsm6dso_fifo {

namespace {
constexpr uint8_t HAVE_GYRO = 0x01;
constexpr uint8_t HAVE_ACCEL = 0x02;
constexpr uint8_t HAVE_TIMESTAMP = 0x04;
constexpr uint8_t HAVE_ALL = HAVE_GYRO | HAVE_ACCEL | HAVE_TIMESTAMP;

bool tag_parity_ok(uint8_t tag) {
  uint8_t n = 0;
  for (int i = 0; i < 8; ++i) n += static_cast<uint8_t>((tag >> i) & 1U);
  return (n & 1U) == 0U;
}
}  // namespace

void decoder::reset() {
  for (auto& slot : slots_) slot = slot_state{};
  stats_ = stats{};
  last_timestamp_ = 0;
  has_last_timestamp_ = false;
  overflow_pending_ = false;
  tag_error_pending_ = false;
  resync_pending_ = true;
}

void decoder::note_overflow() {
  ++stats_.fifo_overflow;
  overflow_pending_ = true;
}

int16_t decoder::read_i16(const uint8_t* p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                              (static_cast<uint16_t>(p[1]) << 8U));
}

void decoder::note_incomplete(slot_state& slot) {
  if (slot.mask == 0) return;
  ++stats_.tag_error;
  ++stats_.fifo_dropped;
  tag_error_pending_ = true;
  slot.mask = 0;
}

bool decoder::push_word(const uint8_t* word, sample* out) {
  if (word == nullptr || out == nullptr) return false;
  const uint8_t tag = word[0];
  // parity 極性は実機未確認のため、不一致は計数・フラグ付けに留めて復号を
  // 続ける。極性が逆でも制御用 IMU 経路を失わず、キャプチャの TAG_ERROR と
  // tag_error 計数で検出できる。sensor 種別・TAG_CNT・timestamp 連続性の
  // 検査で破損ワードの大半は別途検出される。
  if (!tag_parity_ok(tag)) {
    ++stats_.tag_error;
    tag_error_pending_ = true;
  }
  const uint8_t sensor = static_cast<uint8_t>(tag >> 3U);
  const uint8_t cnt = static_cast<uint8_t>((tag >> 1U) & 0x03U);
  slot_state& slot = slots_[cnt];
  uint8_t bit = 0;

  switch (sensor) {
    case TAG_GYRO_NC:
      bit = HAVE_GYRO;
      if ((slot.mask & bit) != 0) note_incomplete(slot);
      for (int i = 0; i < 3; ++i) slot.gyro[i] = read_i16(&word[1 + 2 * i]);
      break;
    case TAG_ACCEL_NC:
      bit = HAVE_ACCEL;
      if ((slot.mask & bit) != 0) note_incomplete(slot);
      for (int i = 0; i < 3; ++i) slot.accel[i] = read_i16(&word[1 + 2 * i]);
      break;
    case TAG_TIMESTAMP:
      bit = HAVE_TIMESTAMP;
      if ((slot.mask & bit) != 0) note_incomplete(slot);
      slot.timestamp = static_cast<uint32_t>(word[1]) |
                       (static_cast<uint32_t>(word[2]) << 8U) |
                       (static_cast<uint32_t>(word[3]) << 16U) |
                       (static_cast<uint32_t>(word[4]) << 24U);
      break;
    default:
      ++stats_.unexpected_tag;
      return false;
  }

  slot.mask = static_cast<uint8_t>(slot.mask | bit);
  if (slot.mask != HAVE_ALL) return false;

  sample s{};
  for (int i = 0; i < 3; ++i) {
    s.accel_lsb[i] = slot.accel[i];
    s.gyro_lsb[i] = slot.gyro[i];
  }
  s.timestamp_ticks = slot.timestamp;
  slot.mask = 0;

  if (has_last_timestamp_) {
    const int32_t delta =
        static_cast<int32_t>(s.timestamp_ticks - last_timestamp_);
    if (delta <= 0) {
      ++stats_.sequence_error;
      s.flags |= FLAG_TAG_ERROR;
    } else if (static_cast<uint32_t>(delta) >=
               SLOT_PERIOD_TICKS + SLOT_PERIOD_TICKS / 2U) {
      const uint32_t missing =
          (static_cast<uint32_t>(delta) + SLOT_PERIOD_TICKS / 2U) /
              SLOT_PERIOD_TICKS -
          1U;
      if (missing > 0) {
        stats_.fifo_dropped += missing;
        s.flags |= FLAG_GAP;
      }
    }
  }
  last_timestamp_ = s.timestamp_ticks;
  has_last_timestamp_ = true;

  if (overflow_pending_) {
    s.flags |= FLAG_FIFO_OVERFLOW;
    overflow_pending_ = false;
  }
  if (tag_error_pending_) {
    s.flags |= FLAG_TAG_ERROR;
    tag_error_pending_ = false;
  }
  if (resync_pending_) {
    s.flags |= FLAG_RESYNC;
    resync_pending_ = false;
  }
  *out = s;
  return true;
}

}  // namespace bb::lsm6dso_fifo
