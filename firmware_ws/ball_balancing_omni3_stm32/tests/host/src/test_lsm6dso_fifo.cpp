#include "common/lsm6dso_fifo/lsm6dso_fifo.hpp"
#include "test_util.hpp"

namespace bb {
namespace {

uint8_t make_tag(uint8_t sensor, uint8_t cnt) {
  uint8_t tag = static_cast<uint8_t>((sensor << 3U) | (cnt << 1U));
  uint8_t ones = 0;
  for (int i = 0; i < 7; ++i) ones += static_cast<uint8_t>((tag >> i) & 1U);
  if ((ones & 1U) != 0) tag |= 1U;
  return tag;
}

void put_i16(uint8_t* p, int16_t v) {
  const uint16_t u = static_cast<uint16_t>(v);
  p[0] = static_cast<uint8_t>(u & 0xFFU);
  p[1] = static_cast<uint8_t>(u >> 8U);
}

void make_motion_word(uint8_t* w, uint8_t sensor, uint8_t cnt, int16_t x,
                      int16_t y, int16_t z) {
  w[0] = make_tag(sensor, cnt);
  put_i16(&w[1], x);
  put_i16(&w[3], y);
  put_i16(&w[5], z);
}

void make_timestamp_word(uint8_t* w, uint8_t cnt, uint32_t ticks) {
  w[0] = make_tag(lsm6dso_fifo::TAG_TIMESTAMP, cnt);
  w[1] = static_cast<uint8_t>(ticks & 0xFFU);
  w[2] = static_cast<uint8_t>((ticks >> 8U) & 0xFFU);
  w[3] = static_cast<uint8_t>((ticks >> 16U) & 0xFFU);
  w[4] = static_cast<uint8_t>((ticks >> 24U) & 0xFFU);
  w[5] = 0x77;
  w[6] = 0;
}

void push_slot(lsm6dso_fifo::decoder& d, uint8_t cnt, uint32_t ticks,
               bool timestamp_first = false) {
  uint8_t w[7] = {};
  lsm6dso_fifo::sample out{};
  if (timestamp_first) {
    make_timestamp_word(w, cnt, ticks);
    CHECK_TRUE(!d.push_word(w, &out));
  }
  make_motion_word(w, lsm6dso_fifo::TAG_GYRO_NC, cnt, 1, -2, 300);
  CHECK_TRUE(!d.push_word(w, &out));
  make_motion_word(w, lsm6dso_fifo::TAG_ACCEL_NC, cnt, 100, -200, 300);
  CHECK_TRUE(!d.push_word(w, &out));
  if (!timestamp_first) {
    make_timestamp_word(w, cnt, ticks);
    CHECK_TRUE(d.push_word(w, &out));
  } else {
    // timestamp を先に入れた場合でも、最後の main sensor で揃う。
    // 上の accel push で揃っているためここには来ない。
  }
}

}  // namespace

void lsm6dso_fifo_tests() {
  {
    lsm6dso_fifo::decoder d;
    uint8_t w[7] = {};
    lsm6dso_fifo::sample s{};
    make_timestamp_word(w, 0, 1000);
    CHECK_TRUE(!d.push_word(w, &s));
    make_motion_word(w, lsm6dso_fifo::TAG_GYRO_NC, 0, 1, -2, 3);
    CHECK_TRUE(!d.push_word(w, &s));
    make_motion_word(w, lsm6dso_fifo::TAG_ACCEL_NC, 0, 100, -200, 300);
    CHECK_TRUE(d.push_word(w, &s));
    CHECK_TRUE(s.timestamp_ticks == 1000);
    CHECK_TRUE(s.gyro_lsb[0] == 1 && s.gyro_lsb[1] == -2 && s.gyro_lsb[2] == 3);
    CHECK_TRUE(s.accel_lsb[0] == 100 && s.accel_lsb[1] == -200 &&
               s.accel_lsb[2] == 300);
    CHECK_TRUE((s.flags & lsm6dso_fifo::FLAG_RESYNC) != 0);
  }
  {
    lsm6dso_fifo::decoder d;
    uint8_t w[7] = {};
    lsm6dso_fifo::sample s{};
    make_timestamp_word(w, 0, 1000);
    (void)d.push_word(w, &s);
    make_motion_word(w, lsm6dso_fifo::TAG_GYRO_NC, 0, 0, 0, 0);
    (void)d.push_word(w, &s);
    make_motion_word(w, lsm6dso_fifo::TAG_ACCEL_NC, 0, 0, 0, 0);
    (void)d.push_word(w, &s);

    make_timestamp_word(w, 1, 1096);
    (void)d.push_word(w, &s);
    make_motion_word(w, lsm6dso_fifo::TAG_GYRO_NC, 1, 0, 0, 0);
    (void)d.push_word(w, &s);
    make_motion_word(w, lsm6dso_fifo::TAG_ACCEL_NC, 1, 0, 0, 0);
    CHECK_TRUE(d.push_word(w, &s));
    const lsm6dso_fifo::stats st = d.get_stats();
    CHECK_TRUE(st.fifo_dropped == 1);
    CHECK_TRUE((s.flags & lsm6dso_fifo::FLAG_GAP) != 0);
  }
  {
    lsm6dso_fifo::decoder d;
    uint8_t w[7] = {};
    lsm6dso_fifo::sample s{};
    make_motion_word(w, lsm6dso_fifo::TAG_GYRO_NC, 0, 0, 0, 0);
    w[0] ^= 1U;  // parity を奇数へ壊す
    CHECK_TRUE(!d.push_word(w, &s));
    CHECK_TRUE(d.get_stats().tag_error == 1);
    // parity 不一致は非致命: 同一 slot の残りが揃えば復号し TAG_ERROR
    // を付ける。
    make_motion_word(w, lsm6dso_fifo::TAG_ACCEL_NC, 0, 7, 8, 9);
    CHECK_TRUE(!d.push_word(w, &s));
    make_timestamp_word(w, 0, 480);
    CHECK_TRUE(d.push_word(w, &s));
    CHECK_TRUE(s.accel_lsb[0] == 7 && s.accel_lsb[2] == 9);
    CHECK_TRUE((s.flags & lsm6dso_fifo::FLAG_TAG_ERROR) != 0);
    CHECK_TRUE(d.get_stats().tag_error == 1);
  }
  {
    lsm6dso_fifo::decoder d;
    d.note_overflow();
    uint8_t w[7] = {};
    lsm6dso_fifo::sample s{};
    make_timestamp_word(w, 0, 48);
    (void)d.push_word(w, &s);
    make_motion_word(w, lsm6dso_fifo::TAG_GYRO_NC, 0, 0, 0, 0);
    (void)d.push_word(w, &s);
    make_motion_word(w, lsm6dso_fifo::TAG_ACCEL_NC, 0, 0, 0, 0);
    CHECK_TRUE(d.push_word(w, &s));
    CHECK_TRUE((s.flags & lsm6dso_fifo::FLAG_FIFO_OVERFLOW) != 0);
    CHECK_TRUE(d.get_stats().fifo_overflow == 1);
  }
}

}  // namespace bb
