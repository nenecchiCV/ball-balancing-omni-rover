function imu = ballbotImuFromJoint(jointMeasurement, p)
%BALLBOTIMUFROMJOINT Convert 6-DOF Joint sensing into a 6-axis IMU.
% Input: [q_WB(4); accelerationWorld(3); angularVelocityBody(3)].
% When the runtime sensor-input mux is applied, three wheel angular
% displacements [rad] are appended for the self-excited vibration model.
%
% Sensor realism (p.imu): when p.imu.enabled is set the ideal reading is
% corrupted with the mounted LSM6DSV16X's measured behaviour -- constant
% zero-rate bias, output noise at the datasheet density, and word-length
% quantization.  The default multi-rate path samples internally at
% p.imu.odrHz, applies the structural vibration path and configurable
% built-in filters, then acquires at the estimator rate by polling or
% FIFO decimation.  Set p.imu.multiRateEnabled=false for the legacy
% control-rate sample path.  Noise uses fixed-seed streams so a run is
% reproducible; `clear functions` restores the same sequence.

persistent sensorState legacyNoiseStream legacySampleIndex

quaternion = jointMeasurement(1:4);
quaternion = quaternion/max(norm(quaternion), eps);
rotationWorldFromBody = quaternionToRotation(quaternion);
accelerationWorld = jointMeasurement(5:7);
angularVelocityBody = jointMeasurement(8:10);
angularVelocityBody(3) = angularVelocityBody(3) + ...
    p.simulation.imuYawBias;
imu = ballbotIdealImu(rotationWorldFromBody, accelerationWorld, ...
    angularVelocityBody, p);

if ~(isfield(p, "imu") && isfield(p.imu, "enabled") && p.imu.enabled)
    return
end

wheelDisplacement = zeros(3, 1);
if numel(jointMeasurement) >= 13
    wheelDisplacement = jointMeasurement(11:13);
end
if isfield(p, "estimator") && isfield(p.estimator, "sampleTime")
    controlSampleTime = p.estimator.sampleTime;
else
    controlSampleTime = 0.005;
end

multiRateEnabled = true;
if isfield(p.imu, "multiRateEnabled")
    multiRateEnabled = p.imu.multiRateEnabled;
end
if multiRateEnabled
    if ~isfield(p, 'vibration')
        % Backward compatibility for callers/tests that build an older
        % parameter struct with p.imu but without environment fields.
        p.vibration = ballbotVibrationParameters('E0');
    end
    [imu, sensorState] = ballbotImuMultirateStep(imu, ...
        rotationWorldFromBody, wheelDisplacement, controlSampleTime, ...
        p, sensorState);
    return
end

% Legacy 200 Hz direct-sample path, retained for regression comparison.
if isempty(legacyNoiseStream)
    legacyNoiseStream = RandStream("Threefry", "Seed", p.imu.noiseSeed);
    legacySampleIndex = 0;
end
legacySampleIndex = legacySampleIndex + 1;
specificForceBody = imu(1:3) + p.imu.accelBias(:);
gyroBody = imu(4:6) + p.imu.gyroBias(:);
if p.imu.vibrationAmplitude > 0
    specificForceBody = specificForceBody + ...
        p.imu.vibrationAxis(:)*p.imu.vibrationAmplitude* ...
        sin(2*pi*p.imu.vibrationFrequencyHz* ...
        legacySampleIndex*controlSampleTime);
end
specificForceBody = specificForceBody + ...
    p.imu.accelNoiseDensity/sqrt(2*controlSampleTime)* ...
    randn(legacyNoiseStream, 3, 1);
gyroBody = gyroBody + ...
    p.imu.gyroNoiseDensity/sqrt(2*controlSampleTime)* ...
    randn(legacyNoiseStream, 3, 1);
if p.imu.accelQuantum > 0
    specificForceBody = p.imu.accelQuantum* ...
        round(specificForceBody/p.imu.accelQuantum);
end
if p.imu.gyroQuantum > 0
    gyroBody = p.imu.gyroQuantum*round(gyroBody/p.imu.gyroQuantum);
end
imu = [specificForceBody; gyroBody];
end

function rotation = quaternionToRotation(quaternion)
w = quaternion(1);
x = quaternion(2);
y = quaternion(3);
z = quaternion(4);
rotation = [1 - 2*(y^2 + z^2), 2*(x*y - z*w), 2*(x*z + y*w); ...
    2*(x*y + z*w), 1 - 2*(x^2 + z^2), 2*(y*z - x*w); ...
    2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x^2 + y^2)];
end
