"""Shared vibration-source and multi-rate IMU acquisition model.

This is the fastsim port of ballbotFloorVibrationAccel.m,
ballbotSelfVibrationAccel.m, ballbotVibrationPlaybackSample.m, and
ballbotImuMultirateStep.m.  SI units and field names match the MATLAB
parameter struct.
"""
from copy import deepcopy
from pathlib import Path

import numpy as np


def _as_column3(values):
    a = np.asarray(values, dtype=float)
    if a.size == 0:
        return np.zeros((0, 3))
    if a.ndim == 1:
        if a.size != 3:
            raise ValueError("playback channels must have three columns")
        a = a.reshape(1, 3)
    if a.shape[1] != 3 and a.shape[0] == 3:
        a = a.T
    if a.shape[1] != 3:
        raise ValueError("playback channels must be Nx3")
    return a


def normalize_playback(source):
    """Normalize a playback dict or CSV/NPZ path to the common layout."""
    out = dict(
        enabled=False, file="", time=np.zeros(0),
        accelBody=np.zeros((0, 3)), gyroBody=np.zeros((0, 3)),
        accelWorld=np.zeros((0, 3)), loop=False, meanRemoval=False,
        scale=1.0, plantCouplingEnabled=True)
    if source is None:
        return out
    if isinstance(source, (str, Path)):
        path = Path(source)
        if not path.exists():
            raise FileNotFoundError(path)
        out["file"] = str(path)
        if path.suffix.lower() == ".npz":
            loaded = np.load(path)
            source = {k: loaded[k] for k in loaded.files}
        elif path.suffix.lower() == ".csv":
            raw = np.loadtxt(path, delimiter=",", ndmin=2)
            source = {"time": raw[:, 0]}
            if raw.shape[1] >= 4:
                source["accelBody"] = raw[:, 1:4]
            if raw.shape[1] >= 7:
                source["gyroBody"] = raw[:, 4:7]
            if raw.shape[1] >= 10:
                source["accelWorld"] = raw[:, 7:10]
        else:
            raise ValueError(f"unsupported playback file: {path}")
    if not isinstance(source, dict):
        raise TypeError("playback source must be a dict or CSV/NPZ path")

    def alias(names, default):
        for name in names:
            if name in source and np.asarray(source[name]).size != 0:
                return source[name]
        return default

    if source.get("file") and np.asarray(source.get("time", [])).size == 0:
        nested = normalize_playback(source["file"])
        nested["enabled"] = bool(source.get("enabled", nested["enabled"]))
        for key in ("loop", "meanRemoval", "scale", "plantCouplingEnabled"):
            if key in source:
                nested[key] = source[key]
        source = nested

    out["enabled"] = bool(source.get("enabled", True))
    out["file"] = source.get("file", out["file"])
    out["loop"] = bool(source.get("loop", False))
    out["meanRemoval"] = bool(source.get("meanRemoval", False))
    out["scale"] = float(source.get("scale", 1.0))
    out["plantCouplingEnabled"] = bool(source.get("plantCouplingEnabled", True))
    out["time"] = np.asarray(alias(("time", "t"), np.zeros(0)), dtype=float).reshape(-1)
    n = len(out["time"])
    out["accelBody"] = _as_column3(alias(
        ("accelBody", "accelerationBody", "accel", "acc"), np.zeros((0, 3))))
    out["gyroBody"] = _as_column3(alias(("gyroBody", "gyro"), np.zeros((0, 3))))
    out["accelWorld"] = _as_column3(alias(
        ("accelWorld", "floorAccelWorld"), np.zeros((0, 3))))
    if n == 0:
        out["enabled"] = False
        return out
    for key in ("accelBody", "gyroBody", "accelWorld"):
        if len(out[key]) not in (0, n):
            raise ValueError("playback channel length must match time")
    order = np.argsort(out["time"])
    out["time"] = out["time"][order]
    unique_idx = np.unique(out["time"], return_index=True)[1]
    unique_idx = np.sort(unique_idx)
    out["time"] = out["time"][unique_idx]
    for key in ("accelBody", "gyroBody", "accelWorld"):
        if len(out[key]) == n:
            out[key] = out[key][order][unique_idx]
        if out["meanRemoval"] and len(out[key]):
            out[key] = out[key] - out[key].mean(axis=0)
        if out["scale"] != 1.0 and len(out[key]):
            out[key] = out["scale"] * out[key]
    return out


def _interp_channel(time_vector, samples, t):
    if len(samples) != len(time_vector):
        return np.zeros(3)
    return np.array([np.interp(t, time_vector, samples[:, i]) for i in range(3)])


def playback_sample(t, playback):
    """Linearly interpolate normalized playback; zeros outside capture."""
    zero = np.zeros(3)
    if not isinstance(playback, dict) or not playback.get("enabled", False):
        return zero, zero, zero
    time_vector = np.asarray(playback.get("time", []), dtype=float)
    if len(time_vector) < 2:
        return zero, zero, zero
    sample_t = float(t)
    if playback.get("loop", False):
        span = time_vector[-1] - time_vector[0]
        if span > 0:
            sample_t = time_vector[0] + (sample_t - time_vector[0]) % span
    elif sample_t < time_vector[0] or sample_t > time_vector[-1]:
        return zero, zero, zero
    return (
        _interp_channel(time_vector, playback.get("accelBody", np.zeros((0, 3))), sample_t),
        _interp_channel(time_vector, playback.get("gyroBody", np.zeros((0, 3))), sample_t),
        _interp_channel(time_vector, playback.get("accelWorld", np.zeros((0, 3))), sample_t))


def _impulse_acceleration(tau, impulse_velocity, frequency_hz, q):
    if tau < 0 or impulse_velocity == 0 or frequency_hz <= 0 or q <= 0:
        return 0.0
    omega = 2 * np.pi * frequency_hz
    zeta = 1 / (2 * q)
    damped = omega * np.sqrt(max(1 - zeta**2, np.finfo(float).eps))
    decay = np.exp(-zeta * omega * tau)
    displacement = impulse_velocity / damped * decay * np.sin(damped * tau)
    velocity = impulse_velocity * decay * (
        np.cos(damped * tau) - zeta * omega / damped * np.sin(damped * tau))
    return -omega**2 * displacement - 2 * zeta * omega * velocity


def _impulse_train_acceleration(t, start_time, step_period, impulse_velocity,
                                frequency_hz, q):
    if t < start_time:
        return 0.0
    count = int(np.floor((t - start_time) / step_period))
    return sum(
        _impulse_acceleration(t - (start_time + k * step_period),
                              impulse_velocity, frequency_hz, q)
        for k in range(count + 1))


def floor_acceleration(t, vibration, playback=None, include_playback=True):
    """World-frame synthetic/playback floor acceleration [m/s^2]."""
    acc = np.zeros(3)
    if not isinstance(vibration, dict) or "floor" not in vibration:
        return acc
    floor = vibration["floor"]
    if floor.get("enabled", False):
        axis = np.asarray(floor["horizontalAxisWorld"], dtype=float).reshape(3)
        axis /= max(np.linalg.norm(axis), np.finfo(float).eps)
        period = 1.0 / floor["stepRateHz"]
        horizontal = _impulse_train_acceleration(
            t, floor["startTime"], period, floor["horizontalImpulseVelocity"],
            floor["horizontalNaturalFrequencyHz"], floor["horizontalQ"])
        vertical = _impulse_train_acceleration(
            t, floor["startTime"], period, floor["verticalImpulseVelocity"],
            floor["verticalNaturalFrequencyHz"], floor["verticalQ"])
        acc += horizontal * axis + np.array([0.0, 0.0, vertical])
    if include_playback and vibration.get("playback", {}).get("enabled", False):
        pb = vibration["playback"] if playback is None else playback
        acc = acc + playback_sample(t, pb)[2]
    return acc


def self_vibration_accel(t, wheel_displacement, wheel_rate, vibration):
    """Wheel-speed-linked body-frame vibration [m/s^2]."""
    if not isinstance(vibration, dict) or not vibration.get("self", {}).get("enabled", False):
        return np.zeros(3)
    selfp = vibration["self"]
    theta = np.asarray(wheel_displacement, dtype=float).reshape(-1)
    rate = np.asarray(wheel_rate, dtype=float).reshape(-1)
    reference = max(abs(selfp["referenceWheelSpeed"]), np.finfo(float).eps)
    axis = np.asarray(selfp["rollerAxisBody"], dtype=float).reshape(3)
    axis /= max(np.linalg.norm(axis), np.finfo(float).eps)
    roller = 0.0
    harmonics = selfp["rollerHarmonics"]
    gains = selfp["rollerHarmonicGain"]
    for i in range(min(3, len(rate))):
        phase = selfp["rollerCount"] * theta[i]
        harmonic_sum = sum(
            gains[j] * np.sin(harmonics[j] * phase)
            for j in range(min(len(harmonics), len(gains))))
        roller += abs(rate[i]) / reference * harmonic_sum / 3.0
    acc = axis * selfp["rollerAmplitude"] * roller

    pwm_axis = np.asarray(selfp["pwmAxisBody"], dtype=float).reshape(3)
    pwm_axis /= max(np.linalg.norm(pwm_axis), np.finfo(float).eps)
    mean_speed_scale = np.mean(np.abs(rate)) / reference
    acc += pwm_axis * selfp["pwmAmplitude"] * mean_speed_scale * np.sin(
        2 * np.pi * selfp["pwmFrequencyHz"] * t)
    return acc


def base_excited_second_order_step(position, velocity, input_accel, dt,
                                   frequency_hz, q):
    """Exact constant-input step of the sensor-mount resonance model."""
    if frequency_hz <= 0 or q <= 0.5:
        raise ValueError("frequencyHz must be positive and Q must exceed 1/2")
    omega = 2 * np.pi * frequency_hz
    zeta = 1 / (2 * q)
    damped = omega * np.sqrt(1 - zeta**2)
    c = np.cos(damped * dt)
    s = np.sin(damped * dt)
    decay = np.exp(-zeta * omega * dt)
    ratio = zeta * omega / damped
    a11 = decay * (c + ratio * s)
    a12 = decay * s / damped
    a21 = -decay * omega**2 * s / damped
    a22 = decay * (c - ratio * s)
    steady = -input_accel / omega**2
    rel = position - steady
    pos_out = steady + a11 * rel + a12 * velocity
    vel_out = a21 * rel + a22 * velocity
    accel_out = -omega**2 * pos_out - 2 * zeta * omega * vel_out
    return pos_out, vel_out, accel_out


def _lowpass3_step(values, state, dt, enabled, cutoff_hz, order):
    if not enabled or cutoff_hz <= 0 or order <= 0:
        return np.asarray(values, dtype=float).copy(), state
    x = np.asarray(values, dtype=float).reshape(1, 3)
    if state is None or state.shape != (order, 3):
        state = np.repeat(x, order, axis=0)
    alpha = 1 - np.exp(-2 * np.pi * cutoff_hz * dt)
    stage = x[0].copy()
    for k in range(order):
        state[k] += alpha * (stage - state[k])
        stage = state[k].copy()
    return stage.copy(), state


class MultiRateImu:
    """Stateful ODR -> structural/filter/noise -> 200 Hz acquisition model."""

    def __init__(self, imu_params, vibration_params, control_sample_time,
                 noise_seed_offset=0):
        self.imu = deepcopy(imu_params)
        self.vibration = deepcopy(vibration_params)
        self.Ts = float(control_sample_time)
        self.odr = float(self.imu["odrHz"])
        self.dt = 1.0 / self.odr
        seed = int(self.imu.get("noiseSeed", 0)) + int(noise_seed_offset)
        self.rng = np.random.default_rng(seed)
        self.vib_rng = np.random.default_rng(
            int(self.vibration.get("broadband", {}).get("seed", 0)))
        playback = self.vibration.get("playback", {})
        self.playback = normalize_playback(playback) if playback.get("enabled", False) else None
        self.reset()

    def reset(self):
        self.time = -self.Ts
        self.next_odr_index = 0
        self.prev_ideal = None
        self.prev_wheel = None
        self.structure_pos = np.zeros(3)
        self.structure_vel = np.zeros(3)
        self.structure_initialized = False
        self.accel_filter_state = None
        self.gyro_filter_state = None
        self.latest = np.zeros(6)

    def _internal_sample(self, base_spec, base_gyro, t, rotation,
                         wheel_pos, wheel_rate):
        pb_accel, pb_gyro, _ = playback_sample(t, self.playback)
        floor_world = floor_acceleration(t, self.vibration, self.playback)
        floor_body = rotation.T @ floor_world
        legacy = np.zeros(3)
        if self.imu.get("vibrationAmplitude", 0.0) > 0:
            legacy = (np.asarray(self.imu["vibrationAxis"], dtype=float)
                      * self.imu["vibrationAmplitude"]
                      * np.sin(2 * np.pi * self.imu["vibrationFrequencyHz"] * t))
        self_accel = self_vibration_accel(t, wheel_pos, wheel_rate, self.vibration)
        broadband = np.zeros(3)
        broad = self.vibration.get("broadband", {})
        if broad.get("enabled", False) and broad.get("noiseDensity", 0.0) > 0:
            broadband = (broad["noiseDensity"] / np.sqrt(2 * self.dt)
                         * self.vib_rng.normal(size=3))

        spec_input = base_spec + floor_body + legacy + self_accel + broadband + pb_accel
        gyro_input = base_gyro + pb_gyro
        spec_filtered = spec_input.copy()
        structure = self.vibration.get("structure", {})
        if structure.get("enabled", False):
            for axis in range(3):
                freq = structure["frequencyHz"][axis]
                omega = 2 * np.pi * freq
                if not self.structure_initialized:
                    self.structure_pos[axis] = -spec_input[axis] / omega**2
                    self.structure_vel[axis] = 0.0
                    spec_filtered[axis] = spec_input[axis]
                else:
                    (self.structure_pos[axis], self.structure_vel[axis],
                     spec_filtered[axis]) = base_excited_second_order_step(
                        self.structure_pos[axis], self.structure_vel[axis],
                        spec_input[axis], self.dt, freq, structure["Q"][axis])
            self.structure_initialized = True

        spec_filtered, self.accel_filter_state = _lowpass3_step(
            spec_filtered, self.accel_filter_state, self.dt,
            self.imu.get("accelLowPassEnabled", False),
            self.imu.get("accelLowPassCutoffHz", 0.0),
            int(self.imu.get("lowPassOrder", 1)))
        gyro_filtered, self.gyro_filter_state = _lowpass3_step(
            gyro_input, self.gyro_filter_state, self.dt,
            self.imu.get("gyroLowPassEnabled", False),
            self.imu.get("gyroLowPassCutoffHz", 0.0),
            int(self.imu.get("lowPassOrder", 1)))
        spec_filtered = spec_filtered + np.asarray(self.imu.get("accelBias", np.zeros(3)))
        gyro_filtered = gyro_filtered + np.asarray(self.imu.get("gyroBias", np.zeros(3)))

        if self.imu.get("accelNoiseDensity", 0.0) > 0:
            spec_filtered = spec_filtered + (self.imu["accelNoiseDensity"]
                / np.sqrt(2 * self.dt)) * self.rng.normal(size=3)
        if self.imu.get("gyroNoiseDensity", 0.0) > 0:
            gyro_filtered = gyro_filtered + (self.imu["gyroNoiseDensity"]
                / np.sqrt(2 * self.dt)) * self.rng.normal(size=3)
        if self.imu.get("accelQuantum", 0.0) > 0:
            q = self.imu["accelQuantum"]
            spec_filtered = q * np.round(spec_filtered / q)
        if self.imu.get("gyroQuantum", 0.0) > 0:
            q = self.imu["gyroQuantum"]
            gyro_filtered = q * np.round(gyro_filtered / q)
        return spec_filtered, gyro_filtered, floor_world

    @staticmethod
    def _acquire(fifo_spec, fifo_gyro, imu):
        mode = str(imu.get("acquisitionMode", "polling")).lower()
        if mode == "polling":
            return fifo_spec[-1].copy(), fifo_gyro[-1].copy()
        if mode not in ("fifodecimate", "fifo", "decimate"):
            raise ValueError(f"unknown IMU acquisition mode {imu.get('acquisitionMode')}")
        coeff = np.asarray(imu.get("decimationCoefficients", []), dtype=float).reshape(-1)
        if coeff.size:
            taps = min(coeff.size, len(fifo_spec))
            coeff = coeff[-taps:]
            coeff = coeff / coeff.sum()
            return (coeff @ fifo_spec[-taps:]), (coeff @ fifo_gyro[-taps:])
        taps = int(imu.get("fifoDecimationTaps", 0))
        if taps <= 0 or taps > len(fifo_spec):
            taps = len(fifo_spec)
        return fifo_spec[-taps:].mean(axis=0), fifo_gyro[-taps:].mean(axis=0)

    def step(self, ideal_imu, rotation, wheel_displacement):
        """Advance one control period; returns (imu6, info)."""
        ideal = np.asarray(ideal_imu, dtype=float).reshape(6)
        wheel = np.asarray(wheel_displacement, dtype=float).reshape(3)
        if self.prev_ideal is None:
            self.prev_ideal = ideal.copy()
            self.prev_wheel = wheel.copy()
        self.time += self.Ts
        end = self.time
        start = end - self.Ts
        fifo_spec = []
        fifo_gyro = []
        floor_world = np.zeros(3)
        while self.next_odr_index / self.odr <= end + 1e-12:
            t = max(0.0, self.next_odr_index / self.odr)
            blend = min(max((t - start) / self.Ts, 0.0), 1.0)
            base = self.prev_ideal + blend * (ideal - self.prev_ideal)
            pos = self.prev_wheel + blend * (wheel - self.prev_wheel)
            rate = (wheel - self.prev_wheel) / self.Ts
            spec, gyro, floor_world = self._internal_sample(
                base[:3], base[3:], t, rotation, pos, rate)
            fifo_spec.append(spec)
            fifo_gyro.append(gyro)
            self.next_odr_index += 1
        if fifo_spec:
            spec_out, gyro_out = self._acquire(
                np.asarray(fifo_spec), np.asarray(fifo_gyro), self.imu)
            out = np.concatenate([spec_out, gyro_out])
        else:
            out = self.latest.copy()
        self.latest = out.copy()
        self.prev_ideal = ideal.copy()
        self.prev_wheel = wheel.copy()
        return out, {"time": end, "odrSampleCount": len(fifo_spec),
                     "floorAccelWorld": floor_world.copy()}
