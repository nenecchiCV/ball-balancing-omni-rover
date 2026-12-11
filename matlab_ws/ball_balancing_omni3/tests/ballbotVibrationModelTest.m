classdef ballbotVibrationModelTest < matlab.unittest.TestCase
    %BALLBOTVIBRATIONMODELTEST Component tests for vibration and IMU acquisition.

    methods (TestClassSetup)
        function addSourceFolder(testCase)
            sourceFolder = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.PathFixture(sourceFolder));
        end
    end

    methods (Test)
        function testEnvironmentPresets(testCase)
            e0 = ballbotVibrationParameters('E0');
            e1 = ballbotVibrationParameters('E1');
            e2 = ballbotVibrationParameters('E2');
            e3 = ballbotVibrationParameters('E3');

            testCase.verifyFalse(e0.floor.enabled);
            testCase.verifyFalse(e0.broadband.enabled);
            testCase.verifyTrue(e1.floor.enabled);
            testCase.verifyTrue(e1.broadband.enabled);
            testCase.verifyGreaterThan(e2.floor.verticalImpulseVelocity, ...
                e1.floor.verticalImpulseVelocity);
            testCase.verifyGreaterThan(e2.broadband.noiseDensity, ...
                e1.broadband.noiseDensity);
            testCase.verifyTrue(e3.self.enabled);
            testCase.verifyEqual(e3.environment, 'E3');

            % Residual gyro bias: quiet E0 calibrates cleanly, while
            % the vibration classes carry the datasheet-derived
            % uncompensated residual (86% of the LSM6DSO +/-1 dps
            % zero-rate offset).
            testCase.verifyEqual(e0.sensorResidualGyroBias, zeros(3, 1));
            for env = {e1, e2, e3}
                testCase.verifyEqual(env{1}.sensorResidualGyroBias, ...
                    0.015*ones(3, 1), AbsTol=1.0e-15);
            end
        end

        function testFloorWaveformIsTimeDeterministic(testCase)
            vibration = ballbotVibrationParameters('E1');

            before = ballbotFloorVibrationAccel(0.05, vibration);
            first = ballbotFloorVibrationAccel(0.2, vibration);
            repeat = ballbotFloorVibrationAccel(0.2, vibration);

            testCase.verifyEqual(before, zeros(3, 1), AbsTol=1.0e-15);
            testCase.verifyEqual(first, repeat, AbsTol=1.0e-15);
            testCase.verifyEqual(first(2), 0, AbsTol=1.0e-15);
            testCase.verifyEqual(first, ...
                [-0.151748412006; 0; 0.554724701347], AbsTol=1.0e-9);
        end

        function testPlaybackInterpolationAndBounds(testCase)
            playback = struct( ...
                'enabled', true, ...
                'time', [0; 1], ...
                'accelBody', [0 0 0; 2 4 6], ...
                'gyroBody', [0 0 0; 0.2 0.4 0.6], ...
                'accelWorld', [0 0 0; 1 2 3], ...
                'loop', false);

            [accel, gyro, world] = ballbotVibrationPlaybackSample(0.5, playback);
            testCase.verifyEqual(accel, [1; 2; 3], AbsTol=1.0e-12);
            testCase.verifyEqual(gyro, [0.1; 0.2; 0.3], AbsTol=1.0e-12);
            testCase.verifyEqual(world, [0.5; 1; 1.5], AbsTol=1.0e-12);

            [accel, gyro, world] = ballbotVibrationPlaybackSample(1.1, playback);
            testCase.verifyEqual(accel, zeros(3, 1));
            testCase.verifyEqual(gyro, zeros(3, 1));
            testCase.verifyEqual(world, zeros(3, 1));

            normalized = ballbotVibrationPlaybackData(struct( ...
                'enabled', true, ...
                'time', [1; 0], ...
                'accelBody', [3 3 3; 1 1 1], ...
                'gyroBody', zeros(2, 3), ...
                'accelWorld', zeros(2, 3), ...
                'meanRemoval', true, ...
                'scale', 2.0));
            testCase.verifyEqual(normalized.time, [0; 1]);
            testCase.verifyEqual(normalized.accelBody, ...
                [-2 -2 -2; 2 2 2], AbsTol=1.0e-12);
        end

        function testSelfVibrationIsWheelSpeedLinked(testCase)
            vibration = ballbotVibrationParameters('E3');
            displacement = [0.2; 0.4; 0.6];
            stationary = ballbotSelfVibrationAccel(0.37, displacement, zeros(3, 1), vibration);
            slow = ballbotSelfVibrationAccel(0.37, displacement, 2*ones(3, 1), vibration);
            fast = ballbotSelfVibrationAccel(0.37, displacement, 8*ones(3, 1), vibration);

            testCase.verifyEqual(stationary, zeros(3, 1), AbsTol=1.0e-15);
            testCase.verifyTrue(all(isfinite(fast)));
            testCase.verifyGreaterThan(norm(fast), norm(slow));
            vibration.self.enabled = false;
            disabled = ballbotSelfVibrationAccel(0.37, displacement, 8*ones(3, 1), vibration);
            testCase.verifyEqual(disabled, zeros(3, 1));
        end

        function testMultirateConstantIdealPassesThrough(testCase)
            p = minimalImuParams();
            ideal = [0; 0; 9.80665; 0.01; -0.02; 0.03];
            state = [];
            for step = 1:4
                [imu, state, info] = ballbotImuMultirateStep(ideal, eye(3), ...
                    zeros(3, 1), 0.005, p, state);
            end
            testCase.verifyEqual(imu, ideal, AbsTol=1.0e-12);
            testCase.verifyGreaterThanOrEqual(info.odrSampleCount, 4);
            testCase.verifyLessThanOrEqual(info.odrSampleCount, 5);
        end

        function testFloorAccelerationCouplesAtBallContact(testCase)
            p = struct();
            p.contact = struct('ballGround', struct( ...
                'rollingFriction', 0, ...
                'rollingCriticalVelocity', 0.01, ...
                'spinScrubArm', 0, ...
                'spinScrubCriticalRate', 1));
            p.ball = struct('mass', 2, 'radius', 0.05);
            p.vibration = ballbotVibrationParameters('E1');

            ft = ballbotRollingResistance([0; 0; 0; 0; 0; 0; 1; 0.2], p);
            floorAccel = ballbotFloorVibrationAccel(0.2, p.vibration);
            expectedForce = p.ball.mass*floorAccel;

            testCase.verifyEqual(ft(1:3), expectedForce, AbsTol=1.0e-12);
            testCase.verifyEqual(ft(4:6), ...
                cross([0; 0; -p.ball.radius], expectedForce), AbsTol=1.0e-12);
            airborne = ballbotRollingResistance([0; 0; 0; 0; 0; 0; 0; 0.2], p);
            testCase.verifyEqual(airborne, zeros(6, 1), AbsTol=1.0e-15);
        end

        function testFifoDecimationAveragesWithinControlInterval(testCase)
            p = minimalImuParams();
            zero = zeros(6, 1);
            high = [3; 0; 0; 0; 0; 0];

            polling = p;
            polling.imu.acquisitionMode = 'polling';
            statePolling = [];
            [~, statePolling] = ballbotImuMultirateStep(zero, eye(3), ...
                zeros(3, 1), 0.005, polling, statePolling);
            [pollingOut, statePolling] = ballbotImuMultirateStep(high, eye(3), ...
                zeros(3, 1), 0.005, polling, statePolling); %#ok<ASGLU>

            fifovib = p;
            fifovib.imu.acquisitionMode = 'fifoDecimate';
            fifovib.imu.fifoDecimationTaps = 0;
            stateFifo = [];
            [~, stateFifo] = ballbotImuMultirateStep(zero, eye(3), ...
                zeros(3, 1), 0.005, fifovib, stateFifo);
            [fifoOut, stateFifo] = ballbotImuMultirateStep(high, eye(3), ...
                zeros(3, 1), 0.005, fifovib, stateFifo); %#ok<ASGLU>

            testCase.verifyGreaterThan(pollingOut(1), fifoOut(1));
            testCase.verifyGreaterThan(fifoOut(1), 0);
        end
    end
end

function p = minimalImuParams()
%MINIMALIMUPARAMS Deterministic vibration-free acquisition configuration.
p = struct();
p.imu = struct( ...
    'enabled', true, ...
    'noiseSeed', 1, ...
    'odrHz', 833, ...
    'acquisitionMode', 'polling', ...
    'fifoDecimationTaps', 0, ...
    'decimationCoefficients', [], ...
    'accelLowPassEnabled', false, ...
    'gyroLowPassEnabled', false, ...
    'accelLowPassCutoffHz', 100, ...
    'gyroLowPassCutoffHz', 100, ...
    'lowPassOrder', 1, ...
    'gyroNoiseDensity', 0, ...
    'accelNoiseDensity', 0, ...
    'gyroQuantum', 0, ...
    'accelQuantum', 0, ...
    'gyroBias', zeros(3, 1), ...
    'accelBias', zeros(3, 1), ...
    'vibrationAmplitude', 0, ...
    'vibrationFrequencyHz', 37, ...
    'vibrationAxis', [1; 0; 0]);
p.vibration = ballbotVibrationParameters('E0');
p.vibration.structure.enabled = false;
end
