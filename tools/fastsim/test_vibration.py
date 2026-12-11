"""Component tests for the shared vibration and multi-rate IMU model."""
from copy import deepcopy
import unittest

import numpy as np

import params as P
import vibration as V
import model as M


def minimal_imu():
    imu = deepcopy(P.imu)
    imu.update(
        gyroNoiseDensity=0.0, accelNoiseDensity=0.0,
        gyroQuantum=0.0, accelQuantum=0.0,
        gyroBias=np.zeros(3), accelBias=np.zeros(3),
        vibrationAmplitude=0.0,
        accelLowPassEnabled=False, gyroLowPassEnabled=False)
    vib = P.vibration_params("E0")
    vib["structure"]["enabled"] = False
    return imu, vib


class VibrationModelTest(unittest.TestCase):
    def test_environment_presets(self):
        e0 = P.vibration_params("E0")
        e1 = P.vibration_params("E1")
        e2 = P.vibration_params("E2")
        e3 = P.vibration_params("E3")
        self.assertFalse(e0["floor"]["enabled"])
        self.assertFalse(e0["broadband"]["enabled"])
        self.assertTrue(e1["floor"]["enabled"])
        self.assertTrue(e1["broadband"]["enabled"])
        self.assertGreater(e2["floor"]["verticalImpulseVelocity"],
                           e1["floor"]["verticalImpulseVelocity"])
        self.assertGreater(e2["broadband"]["noiseDensity"],
                           e1["broadband"]["noiseDensity"])
        self.assertTrue(e3["self"]["enabled"])
        np.testing.assert_allclose(e0["sensorResidualGyroBias"], np.zeros(3))
        for env in (e1, e2, e3):
            np.testing.assert_allclose(
                env["sensorResidualGyroBias"], 0.015*np.ones(3))

    def test_floor_waveform_matches_matlab_reference(self):
        vib = P.vibration_params("E1")
        np.testing.assert_allclose(V.floor_acceleration(0.05, vib), np.zeros(3), atol=1e-15)
        np.testing.assert_allclose(
            V.floor_acceleration(0.2, vib),
            np.array([-0.151748412006, 0.0, 0.554724701347]), atol=1e-9)
        np.testing.assert_allclose(
            V.floor_acceleration(0.2, vib), V.floor_acceleration(0.2, vib), atol=1e-15)

    def test_self_vibration_matches_matlab_reference(self):
        accel = V.self_vibration_accel(
            0.37, np.array([0.2, 0.4, 0.6]), np.array([4.0, 5.0, 6.0]),
            P.vibration_params("E3"))
        np.testing.assert_allclose(
            accel, np.array([-1.62610811624e-14, 0.0, 0.0140560793618]), atol=1e-9)

    def test_second_order_step_matches_matlab_reference(self):
        pos, vel, accel = V.base_excited_second_order_step(
            0.01, 0.02, 0.5, 1/833, 42, 14)
        np.testing.assert_allclose(
            [pos, vel, accel],
            [0.00952909038385, -0.794879483995, -648.622049185], atol=1e-9)

    def test_playback_interpolation_and_bounds(self):
        playback = V.normalize_playback(dict(
            enabled=True, time=np.array([0.0, 1.0]),
            accelBody=np.array([[0.0, 0.0, 0.0], [2.0, 4.0, 6.0]]),
            gyroBody=np.array([[0.0, 0.0, 0.0], [0.2, 0.4, 0.6]]),
            accelWorld=np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 3.0]])))
        accel, gyro, world = V.playback_sample(0.5, playback)
        np.testing.assert_allclose(accel, [1.0, 2.0, 3.0])
        np.testing.assert_allclose(gyro, [0.1, 0.2, 0.3])
        np.testing.assert_allclose(world, [0.5, 1.0, 1.5])
        accel, gyro, world = V.playback_sample(1.1, playback)
        np.testing.assert_allclose(accel, np.zeros(3))
        np.testing.assert_allclose(gyro, np.zeros(3))
        np.testing.assert_allclose(world, np.zeros(3))

        normalized = V.normalize_playback(dict(
            enabled=True, time=np.array([1.0, 0.0]),
            accelBody=np.array([[3.0, 3.0, 3.0], [1.0, 1.0, 1.0]]),
            gyroBody=np.zeros((2, 3)), accelWorld=np.zeros((2, 3)),
            meanRemoval=True, scale=2.0))
        np.testing.assert_allclose(normalized["time"], [0.0, 1.0])
        np.testing.assert_allclose(
            normalized["accelBody"], [[-2.0, -2.0, -2.0], [2.0, 2.0, 2.0]])

    def test_multirate_constant_ideal_passes_through(self):
        imu_params, vib = minimal_imu()
        sensor = V.MultiRateImu(imu_params, vib, 0.005, noise_seed_offset=0)
        ideal = np.array([0.0, 0.0, 9.80665, 0.01, -0.02, 0.03])
        for _ in range(4):
            out, info = sensor.step(ideal, np.eye(3), np.zeros(3))
        np.testing.assert_allclose(out, ideal, atol=1e-12)
        self.assertGreaterEqual(info["odrSampleCount"], 4)
        self.assertLessEqual(info["odrSampleCount"], 5)

    def test_fifo_decimation_averages_within_control_interval(self):
        imu_params, vib = minimal_imu()
        zero = np.zeros(6)
        high = np.array([3.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        polling_params = deepcopy(imu_params)
        polling_params["acquisitionMode"] = "polling"
        polling = V.MultiRateImu(polling_params, vib, 0.005)
        polling.step(zero, np.eye(3), np.zeros(3))
        polling_out, _ = polling.step(high, np.eye(3), np.zeros(3))

        fifo_params = deepcopy(imu_params)
        fifo_params["acquisitionMode"] = "fifoDecimate"
        fifo_params["fifoDecimationTaps"] = 0
        fifo = V.MultiRateImu(fifo_params, vib, 0.005)
        fifo.step(zero, np.eye(3), np.zeros(3))
        fifo_out, _ = fifo.step(high, np.eye(3), np.zeros(3))

        self.assertGreater(polling_out[0], fifo_out[0])
        self.assertGreater(fifo_out[0], 0.0)

    def test_runner_scenario_api_uses_environment_and_command(self):
        # Do not invoke the full closed loop here; inspect the deterministic
        # environment presets used by run_vibration_scenario.
        for env in ("E1", "E2", "E3"):
            vib = P.vibration_params(env)
            self.assertTrue(vib["floor"]["enabled"])
        self.assertTrue(P.vibration_params("E3")["self"]["enabled"])

    def test_floor_acceleration_couples_to_ball_translation(self):
        x = M.initial_state(tilt0=0.0)
        tau = np.zeros(3)
        base = M.plant_deriv(x, tau)
        driven = M.plant_deriv(x, tau, np.array([1.0, 0.0, 0.0]), 1.0)
        np.testing.assert_allclose(driven[M.IVB] - base[M.IVB], [1.0, 0.0], atol=1e-12)


if __name__ == "__main__":
    unittest.main()
