function vibration = ballbotVibrationParameters(environment)
%BALLBOTVIBRATIONPARAMETERS Vibration-source parameters by environment class.
%   vibration = BALLBOTVIBRATIONPARAMETERS returns the quiet E0 parameter
%   set.  vibration = BALLBOTVIBRATIONPARAMETERS(environment) selects
%   'E0', 'E1', 'E2', or 'E3'.  The classes follow the system vibration
%   environments: E0 is a quiet rigid floor, E1 is continuous walking on a
%   wooden floor 1-3 m away, E2 is close walking/running and household
%   impacts on a wooden floor, and E3 adds maximum-speed self-excitation
%   to the E1 floor.
%
%   Units are SI throughout.  Floor impulseVelocity* values are the
%   velocity increment [m/s] imparted to the corresponding floor-mode
%   oscillator by one footfall.  frequencyHz and Q parameterize the floor
%   and mount second-order modes.  Acceleration amplitudes are [m/s^2],
%   noise densities are [m/s^2/sqrt(Hz)], wheel rates are [rad/s], and
%   angles are [rad].
%
%   The numeric levels are provisional model values pending the measured
%   environment capture.

if nargin < 1 || isempty(environment)
    environment = 'E0';
end
environment = upper(char(environment));

vibration = struct();
vibration.environment = environment;

% Floor vibration: a periodic footfall impulse train drives damped
% second-order horizontal and vertical floor modes.  horizontalAxisWorld
% selects the walking-induced horizontal direction in the world frame.
vibration.floor = struct( ...
    'enabled', false, ...
    'stepRateHz', 1.8, ...
    'startTime', 0.10, ...
    'horizontalImpulseVelocity', 0.006, ...
    'verticalImpulseVelocity', 0.010, ...
    'horizontalNaturalFrequencyHz', 14.0, ...
    'verticalNaturalFrequencyHz', 18.0, ...
    'horizontalQ', 8.0, ...
    'verticalQ', 9.0, ...
    'horizontalAxisWorld', [1; 0; 0], ...
    'plantCouplingEnabled', true, ...
    'plantAccelerationScale', 1.0);

% IMU board/mount structural resonance.  The three axes are independent
% base-excited second-order modes; Q = 1/(2*zeta).  The DC gain is one,
% so the rigid-body measurement is unchanged at low frequency.
vibration.structure = struct( ...
    'enabled', true, ...
    'frequencyHz', [42.0; 42.0; 65.0], ...
    'Q', [14.0; 14.0; 10.0]);

% Wheel-speed-linked vibration.  The omnidirectional-wheel roller pass
% frequency is rollerCount*wheelRate/(2*pi); both the fundamental and the
% configured harmonics are generated from the wheel displacement phase.
% rollerAmplitude is the three-wheel body-axis amplitude scale at
% referenceWheelSpeed.  The PWM term is a speed-scaled sinusoid at the
% drive PWM frequency and is present to reproduce aliasing in the IMU
% acquisition chain rather than to resolve the 20 kHz physical waveform.
vibration.self = struct( ...
    'enabled', false, ...
    'rollerCount', 12, ...
    'referenceWheelSpeed', 8.0, ...
    'rollerAmplitude', 0.12, ...
    'rollerHarmonics', [1, 2], ...
    'rollerHarmonicGain', [1.0, 0.35], ...
    'rollerAxisBody', [0; 0; 1], ...
    'pwmFrequencyHz', 20.0e3, ...
    'pwmAmplitude', 0.020, ...
    'pwmAxisBody', [1; 0; 0]);

% Broadband mechanical floor/body vibration, independent of the IMU's
% electrical output noise.
vibration.broadband = struct( ...
    'enabled', false, ...
    'noiseDensity', 0.004, ...
    'seed', 20261209);

% Measured disturbance playback.  time is [s].  accelBody and gyroBody
% are additive IMU-frame disturbances ([m/s^2], [rad/s]); accelWorld is a
% world-frame floor acceleration [m/s^2] and can also drive the plant.
% Arrays are Nx3.  Set file to a CSV/MAT capture instead of embedding the
% arrays; ballbotVibrationPlaybackData describes the accepted layout.
vibration.playback = struct( ...
    'enabled', false, ...
    'file', '', ...
    'time', zeros(0, 1), ...
    'accelBody', zeros(0, 3), ...
    'gyroBody', zeros(0, 3), ...
    'accelWorld', zeros(0, 3), ...
    'loop', false, ...
    'meanRemoval', false, ...
    'scale', 1.0, ...
    'plantCouplingEnabled', true);

% Residual gyro bias after vibration-corrupted calibration [rad/s].
% This is not a vibration source but a sensing consequence of the
% environment class: the LSM6DSO datasheet zero-rate offset is +/-1 dps
% (0.0175 rad/s) per axis, and the stillness-gated calibration cannot
% converge while the floor shakes (the real machine either never leaves
% CALIBRATE or latches a noise-corrupted bias).  Closed-loop scenarios
% apply this value to p.imu.gyroBias so the estimator faces the
% uncompensated residual the real machine carries under vibration.  E0
% keeps the ideal zero residual because quiet calibration succeeds.
% 0.015 rad/s per axis is 86% of the datasheet worst-case offset, a
% conservative but physically plausible residual; the acceptance sweep
% scales it to cover the uncertain compensation quality.
vibration.sensorResidualGyroBias = zeros(3, 1);

switch environment
    case 'E0'
        % Quiet rigid-floor reference: sources remain off, while the
        % structural transmission path stays part of the sensor model.
    case 'E1'
        vibration.floor.enabled = true;
        vibration.broadband.enabled = true;
        vibration.sensorResidualGyroBias = 0.015*ones(3, 1);
    case 'E2'
        vibration.floor.enabled = true;
        vibration.floor.stepRateHz = 2.2;
        vibration.floor.horizontalImpulseVelocity = 0.012;
        vibration.floor.verticalImpulseVelocity = 0.020;
        vibration.floor.horizontalNaturalFrequencyHz = 18.0;
        vibration.floor.verticalNaturalFrequencyHz = 24.0;
        vibration.floor.horizontalQ = 7.0;
        vibration.floor.verticalQ = 8.0;
        vibration.broadband.enabled = true;
        vibration.broadband.noiseDensity = 0.008;
        vibration.sensorResidualGyroBias = 0.015*ones(3, 1);
    case 'E3'
        vibration.floor.enabled = true;
        vibration.broadband.enabled = true;
        vibration.broadband.noiseDensity = 0.006;
        vibration.self.enabled = true;
        vibration.sensorResidualGyroBias = 0.015*ones(3, 1);
    otherwise
        error('ballbotVibrationParameters:unknownEnvironment', ...
            'unknown vibration environment %s', environment);
end
end
