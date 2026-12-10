classdef ballbotEstimatorStepTest < matlab.unittest.TestCase
    %BALLBOTESTIMATORSTEPTEST Yaw-gyro bias observer unit tests.

    methods (TestClassSetup)
        function addSourceFolder(testCase)
            sourceFolder = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.PathFixture(sourceFolder));
        end
    end

    methods (TestMethodSetup)
        function resetEstimatorPersistents(~)
            % The estimator keeps internal persistent state (window
            % buffer, rest timers, filters) across steps -- correct for
            % one continuous run, but each test is an independent run.
            clear ballbotEstimatorStep ballbotEstimatorUpdate
        end
    end

    methods (Test)
        function testWheelRateBackwardDifference(testCase)
            wheelDisplacement = [0.01; -0.02; 0.03];
            previousWheelDisplacement = zeros(3, 1);

            encoderQuantum = 1.0e-3;
            wheelRate = ballbotWheelRateFromDisplacement( ...
                wheelDisplacement, previousWheelDisplacement, 0.005, ...
                encoderQuantum);

            testCase.verifyEqual(wheelRate, [2; -4; 6], ...
                AbsTol=1.0e-12);

            % Sub-count motion is invisible at the encoder grid.
            wheelRate = ballbotWheelRateFromDisplacement( ...
                0.4*encoderQuantum*ones(3, 1), zeros(3, 1), 0.005, ...
                encoderQuantum);

            testCase.verifyEqual(wheelRate, zeros(3, 1), ...
                AbsTol=1.0e-12);
        end

        function testImuYawBiasInjection(testCase)
            p = ballbotParameters;
            p.simulation.imuYawBias = 0.02;
            jointMeasurement = [1; zeros(9, 1)];

            imu = ballbotImuFromJoint(jointMeasurement, p);

            testCase.verifyEqual(imu, ...
                [0; 0; p.gravity; 0; 0; 0.02], AbsTol=1.0e-12);
        end

        function testStationaryZeroBias(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0);

            [state, estimate, diagnostics] = ...
                ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, 2000);

            testCase.verifyEqual(state(13), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(estimate(4:6), zeros(3, 1), ...
                AbsTol=1.0e-12);
            testCase.verifyTrue(all(isfinite([state; estimate; diagnostics])));
        end

        function testStationaryKnownBiasConvergesWithinFifteenSeconds(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            injectedBias = 0.02;
            imu = ballbotEstimatorStepTest.stationaryImu(p, injectedBias);
            sampleCount = round(15/p.estimator.sampleTime);

            [state, ~, diagnostics] = ...
                ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, sampleCount);

            testCase.verifyLessThan(abs(state(13) - injectedBias), 0.002);
            testCase.verifyEqual(diagnostics(5), 1, AbsTol=0);
        end

        function testQualificationDwellPreventsLearning(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.02);
            sampleCount = round(p.estimator.biasQualificationTime/ ...
                p.estimator.sampleTime);

            [state, ~, diagnostics] = ...
                ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, sampleCount);

            testCase.verifyEqual(state(13), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(diagnostics(5), 0, AbsTol=0);
            testCase.verifyEqual(state(14), ...
                p.estimator.biasQualificationTime, AbsTol=1.0e-12);
        end

        function testWheelMotionPreventsLearning(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.02);
            wheelRate = 2*p.estimator.biasWheelRateThreshold*ones(3, 1);

            [state, ~, diagnostics] = ...
                ballbotEstimatorStepTest.runSamples( ...
                state, imu, wheelRate, p, 1000);

            testCase.verifyEqual(state(13), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(state(14), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(diagnostics(5), 0, AbsTol=0);
        end

        function testAccelerationNormAnomalyPreventsLearning(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.02);
            imu(3) = p.gravity + 2*p.estimator.biasAccelNormThreshold;

            [state, ~, diagnostics] = ...
                ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, 1000);

            testCase.verifyEqual(state(13), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(state(14), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(diagnostics(5), 0, AbsTol=0);
        end

        function testBiasSaturatesAtConfiguredLimit(testCase)
            p = ballbotParameters;
            p.estimator.biasMaximum = 0.01;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.04);

            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, 5000);

            testCase.verifyLessThanOrEqual(abs(state(13)), ...
                p.estimator.biasMaximum + 1.0e-12);
            testCase.verifyEqual(state(13), p.estimator.biasMaximum, ...
                AbsTol=1.0e-8);
        end

        function testLearningResumesAfterMotion(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.02);
            dwellSamples = round(p.estimator.biasQualificationTime/ ...
                p.estimator.sampleTime) + 200;
            wheelRate = 2*p.estimator.biasWheelRateThreshold*ones(3, 1);

            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, dwellSamples);
            biasBeforeMotion = state(13);
            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, wheelRate, p, 200);
            biasAfterMotion = state(13);
            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, dwellSamples);

            testCase.verifyGreaterThan(biasBeforeMotion, 0);
            testCase.verifyEqual(biasAfterMotion, biasBeforeMotion, ...
                AbsTol=1.0e-12);
            testCase.verifyGreaterThan(state(13), biasAfterMotion);
        end

        function testInterfaceAndControllerRegression(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0);

            [state, estimate, diagnostics] = ballbotEstimatorStep( ...
                state, imu, zeros(3, 1), p);
            controllerOutput = ballbotLqiControllerUpdate(estimate, ...
                zeros(3, 1), zeros(2, 1), true, false, ...
                diagnostics(4:6), zeros(3, 1), p);
            motorOutput = ballbotSpeedPiMotorStep( ...
                controllerOutput(1:3), zeros(3, 1), zeros(3, 1), ...
                controllerOutput(6), p);

            testCase.verifySize(state, [14, 1]);
            testCase.verifySize(estimate, [13, 1]);
            testCase.verifySize(diagnostics, [10, 1]);
            testCase.verifyEqual(estimate, zeros(13, 1), ...
                AbsTol=1.0e-10);
            testCase.verifyEqual(motorOutput(1:3), zeros(3, 1), ...
                AbsTol=1.0e-12);
            testCase.verifyEqual(uint8(controllerOutput(6)), uint8(1));
        end

        function testEstimatorUpdatePacking(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0);

            [output, diagnostics] = ballbotEstimatorUpdate( ...
                state, imu, zeros(3, 1), p);

            testCase.verifySize(output, [31, 1]);
            testCase.verifySize(diagnostics, [10, 1]);
            testCase.verifyEqual(output(28), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(output(29:31), diagnostics(4:6), ...
                AbsTol=1.0e-12);
            testCase.verifyEqual(diagnostics(7), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(diagnostics(8), 1, AbsTol=1.0e-12);
            testCase.verifyEqual(diagnostics(9:10), zeros(2, 1), ...
                AbsTol=1.0e-12);
        end

        function testConstantGyroOffsetDoesNotBlockQualification(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            % 0.03 rad/s exceeds the former instantaneous 0.02 rad/s
            % stillness threshold but is a constant zero-rate offset, so
            % mean-removed window statistics must still qualify.
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.03);

            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, 1000);

            testCase.verifyEqual(state(14), p.estimator.biasQualificationTime, ...
                AbsTol=1.0e-12);
        end

        function testSteadyYawRotationPreventsQualification(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            % A constant yaw rate has zero mean-removed std, so only the
            % window-mean gate can stop it from being learned as bias.
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.12);

            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, 1000);

            testCase.verifyEqual(state(14), 0, AbsTol=1.0e-12);
            testCase.verifyEqual(state(13), 0, AbsTol=1.0e-12);
        end

        function testWindowLongerThanCapacityErrors(testCase)
            p = ballbotParameters;
            p.estimator.qualificationWindowTime = 2.0;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0);

            testCase.verifyError(@() ballbotEstimatorStep( ...
                state, imu, zeros(3, 1), p), ...
                'ballbot:EstimatorStep:WindowTooLong');
        end

        function testVibrationStatisticsPreventQualification(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            dt = p.estimator.sampleTime;
            sampleCount = round(2/dt);
            time = (0:sampleCount - 1)'*dt;
            imuBase = ballbotEstimatorStepTest.stationaryImu(p, 0);

            for sampleIndex = 1:sampleCount
                imu = imuBase;
                imu(4) = imu(4) + 0.12*sin(2*pi*3*time(sampleIndex));
                imu(1) = imu(1) + 0.8*sin(2*pi*2*time(sampleIndex));
                state = ballbotEstimatorStep( ...
                    state, imu, zeros(3, 1), p);
            end

            testCase.verifyEqual(state(14), 0, AbsTol=1.0e-12);
        end

        function testWindowedInitialSeedUnderVibration(testCase)
            p = ballbotParameters;
            p.estimator.initialSeedEnabled = true;
            state = ballbotEstimatorInitialState;
            dt = p.estimator.sampleTime;
            sampleCount = round(1.2/dt);
            time = (0:sampleCount - 1)'*dt;
            roll = deg2rad(2);

            for sampleIndex = 1:sampleCount
                imu = [0; p.gravity*sin(roll); p.gravity*cos(roll); 0; 0; 0];
                imu(1) = imu(1) + 0.35*sin(2*pi*2*time(sampleIndex));
                imu(3) = imu(3) + 0.20*sin(2*pi*2.7*time(sampleIndex));
                [state, estimate] = ballbotEstimatorStep( ...
                    state, imu, zeros(3, 1), p);
            end

            testCase.verifyLessThan(abs(estimate(1) - roll), deg2rad(0.5));
        end

        function testAdaptiveNoiseDiagnosticsRespondToVibration(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            dt = p.estimator.sampleTime;
            sampleCount = round(1.5/dt);
            time = (0:sampleCount - 1)'*dt;
            diagnostics = zeros(10, 1);

            for sampleIndex = 1:sampleCount
                imu = ballbotEstimatorStepTest.stationaryImu(p, 0);
                imu(1) = imu(1) + 1.0*sin(2*pi*4*time(sampleIndex));
                imu(3) = imu(3) + 0.4*sin(2*pi*3*time(sampleIndex));
                [state, ~, diagnostics] = ballbotEstimatorStep( ...
                    state, imu, zeros(3, 1), p); %#ok<ASGLU>
            end

            testCase.verifyGreaterThan(diagnostics(7), 0.01);
            testCase.verifyGreaterThan(diagnostics(8), 1);
            testCase.verifySize(diagnostics, [10, 1]);
        end

        function testStartOperationPreservesAttitudeAndQualification(testCase)
            state = (1:14).';
            state(1:4) = [0.9; 0.1; 0.2; 0.3];
            state(1:4) = state(1:4)/norm(state(1:4));

            nextState = ballbotEstimatorStartOperationState(state);

            testCase.verifyEqual(nextState(1:4), state(1:4), AbsTol=1.0e-12);
            testCase.verifyEqual(nextState(5:12), zeros(8, 1), AbsTol=0);
            testCase.verifyEqual(nextState(13:14), state(13:14), AbsTol=0);
        end

        function testYawStartupGuardLatchesAfterConvergence(testCase)
            p = ballbotParameters;

            readyBeforeConvergence = ballbotYawBiasStartupGuard(false, ...
                2*p.controller.yawBiasReadyRateThreshold, true, p);
            readyAfterConvergence = ballbotYawBiasStartupGuard(false, ...
                0.5*p.controller.yawBiasReadyRateThreshold, true, p);
            readyDuringMotion = ballbotYawBiasStartupGuard( ...
                readyAfterConvergence, p.controller.maxYawRate, false, p);

            testCase.verifyFalse(readyBeforeConvergence);
            testCase.verifyTrue(readyAfterConvergence);
            testCase.verifyTrue(readyDuringMotion);
        end

        function testControllerInhibitsYawUntilBiasIsReady(testCase)
            p = ballbotParameters;
            estimate = zeros(13, 1);
            estimate(6) = 0.02;
            biasDiagnostics = [0; 1; p.estimator.biasQualificationTime];
            wheelRate = zeros(3, 1);

            outputNotReady = ballbotLqiControllerUpdate(estimate, ...
                zeros(3, 1), zeros(2, 1), true, false, ...
                biasDiagnostics, wheelRate, p);
            outputReady = ballbotLqiControllerUpdate(estimate, ...
                zeros(3, 1), zeros(2, 1), true, true, ...
                biasDiagnostics, wheelRate, p);
            outputSmallYaw = ballbotLqiControllerUpdate(estimate, ...
                [0; 0; 0.5*p.controller.yawBiasCommandBypassThreshold], ...
                zeros(2, 1), true, false, biasDiagnostics, wheelRate, p);
            outputCommanded = ballbotLqiControllerUpdate(estimate, ...
                [0; 0; 0.2], zeros(2, 1), true, false, ...
                biasDiagnostics, wheelRate, p);

            testCase.verifySize(outputNotReady, [7, 1]);
            testCase.verifyEqual(outputNotReady(7), 0, AbsTol=0);
            testCase.verifyGreaterThan(norm(outputReady(1:3)), 0);
            testCase.verifyEqual(outputReady(7), 1, AbsTol=0);
            testCase.verifyEqual(outputSmallYaw(1:3), ...
                outputNotReady(1:3), AbsTol=1.0e-12);
            testCase.verifyGreaterThan(norm( ...
                outputCommanded(1:3) - outputNotReady(1:3)), 0);
            testCase.verifyEqual(outputCommanded(7), 0, AbsTol=0);
        end

        function testPostLearningYawDrift(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.02);

            [state, estimateBefore] = ...
                ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, ...
                round(15/p.estimator.sampleTime));
            [~, estimateAfter] = ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, ...
                round(10/p.estimator.sampleTime));
            yawDriftDegrees = rad2deg( ...
                abs(estimateAfter(3) - estimateBefore(3)));

            testCase.verifyLessThan(yawDriftDegrees, 0.5);
        end

        function testBiasHeldDuringMotion(testCase)
            p = ballbotParameters;
            state = ballbotEstimatorInitialState;
            imu = ballbotEstimatorStepTest.stationaryImu(p, 0.02);

            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, zeros(3, 1), p, ...
                round(15/p.estimator.sampleTime));
            biasBeforeMotion = state(13);
            wheelRate = 2*p.estimator.biasWheelRateThreshold*ones(3, 1);
            state = ballbotEstimatorStepTest.runSamples( ...
                state, imu, wheelRate, p, ...
                round(5/p.estimator.sampleTime));

            testCase.verifyLessThan(abs(state(13) - biasBeforeMotion), 0.002);
        end
    end

    methods (Static, Access = private)
        function imu = stationaryImu(p, yawBias)
            imu = [0; 0; p.gravity; 0; 0; yawBias];
        end

        function [state, estimate, diagnostics] = runSamples( ...
                state, imu, wheelRate, p, sampleCount)
            estimate = zeros(13, 1);
            diagnostics = zeros(6, 1);
            for sampleIndex = 1:sampleCount
                [state, estimate, diagnostics] = ballbotEstimatorStep( ...
                    state, imu, wheelRate, p);
            end
        end
    end
end
