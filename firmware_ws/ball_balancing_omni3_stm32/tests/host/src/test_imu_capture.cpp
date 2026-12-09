#include "feature/imu_capture/imu_capture.hpp"
#include "test_util.hpp"

namespace bb {

void imu_capture_tests() {
  imu_capture::init();
  CHECK_TRUE(imu_capture::get_state() == imu_capture::state::IDLE);
  CHECK_TRUE(imu_capture::start());
  CHECK_TRUE(!imu_capture::start());

  lsm6dso_fifo::sample s{};
  s.accel_lsb[0] = 11;
  s.accel_lsb[1] = -22;
  s.accel_lsb[2] = 33;
  s.gyro_lsb[0] = -44;
  s.gyro_lsb[1] = 55;
  s.gyro_lsb[2] = -66;
  s.flags = lsm6dso_fifo::FLAG_GAP;
  imu_capture::push_imu(s);
  imu_capture::push_context({{1.234F, -2.345F, 0.0F},
                             {0.12345F, -0.5F, 1.0F},
                             {0.1234F, -0.2345F, 3.0F}});

  CHECK_TRUE(imu_capture::imu_count() == 1);
  CHECK_TRUE(imu_capture::context_count() == 1);
  int16_t v[6] = {};
  imu_capture::imu_at(0, v);
  CHECK_TRUE(v[0] == 11 && v[1] == -22 && v[2] == 33 && v[3] == -44 &&
             v[4] == 55 && v[5] == -66);
  CHECK_TRUE(imu_capture::imu_flags_at(0) == lsm6dso_fifo::FLAG_GAP);
  const imu_capture::context_row r = imu_capture::context_at(0);
  CHECK_TRUE(r.wheel_rate_cradps[0] == 123);
  CHECK_TRUE(r.wheel_rate_cradps[1] == -235);
  CHECK_TRUE(r.motor_cmd_e4[0] == 1235);
  CHECK_TRUE(r.motor_cmd_e4[1] == -5000);
  CHECK_TRUE(r.euler_mrad[0] == 123);
  CHECK_TRUE(r.euler_mrad[1] == -235);

  imu_capture::stop();
  CHECK_TRUE(imu_capture::get_state() == imu_capture::state::IDLE);
  CHECK_TRUE(imu_capture::start());
  for (uint16_t i = 0; i < imu_capture::TARGET_IMU_SAMPLES; ++i) {
    imu_capture::push_imu(s);
  }
  CHECK_TRUE(imu_capture::get_state() == imu_capture::state::COMPLETE);
  CHECK_TRUE(imu_capture::imu_count() == imu_capture::TARGET_IMU_SAMPLES);
  // ダンプ待ち・ダンプ中（COMPLETE）の再 start はバッファを保護して拒否する。
  CHECK_TRUE(!imu_capture::start());
  CHECK_TRUE(imu_capture::imu_count() == imu_capture::TARGET_IMU_SAMPLES);
  imu_capture::finish_dump();
  CHECK_TRUE(imu_capture::get_state() == imu_capture::state::IDLE);
  CHECK_TRUE(imu_capture::start());
  CHECK_TRUE(imu_capture::imu_count() == 0);
  imu_capture::stop();
}

}  // namespace bb
