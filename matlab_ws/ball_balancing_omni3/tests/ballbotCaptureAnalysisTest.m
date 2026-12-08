classdef ballbotCaptureAnalysisTest < matlab.unittest.TestCase
    %BALLBOTCAPTUREANALYSISTEST Capture reader and offline-analysis tests.
    %   Test methods intentionally contain no if/for/try control logic;
    %   data synthesis and evaluation helpers live in the static section.

    properties
        TempFolder
    end

    methods (TestClassSetup)
        function addSourceFolder(testCase)
            sourceFolder = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.PathFixture(sourceFolder));
        end
    end

    methods (TestMethodSetup)
        function createTemporaryFolder(testCase)
            fixture = matlab.unittest.fixtures.TemporaryFolderFixture;
            testCase.applyFixture(fixture);
            testCase.TempFolder = fixture.Folder;
            clear ballbotEstimatorStep ballbotEstimatorUpdate
        end
    end

    methods (Test)
        function testReaderConvertsAndAlignsCapture(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(0.2);
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'reader.csv', spec);
            capture = ballbotCaptureRead(filePath);
            aligned = ballbotCaptureAlign(capture);

            testCase.verifyEqual(capture.meta.imuOdrHz, ...
                spec.imuOdrHz, AbsTol=1.0e-9);
            testCase.verifyEqual(capture.imu.accel(1, 3), 9.80665, ...
                AbsTol=spec.accelScale);
            testCase.verifyEqual(capture.diagnostics.imu.missingCount, 0);
            testCase.verifyEqual(capture.diagnostics.ctx.missingCount, 0);
            testCase.verifySize(capture.ctx.attitude, [40, 3]);
            testCase.verifyEqual( ...
                aligned.diagnostics.validCtxReferenceFraction, 1, ...
                AbsTol=1.0e-12);
        end

        function testReaderAcceptsUnassociatedContextReferences(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(0.2);
            spec.unassociatedCtxSeq = true;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'unassociated.csv', spec);
            capture = ballbotCaptureRead(filePath);
            aligned = ballbotCaptureAlign(capture);

            testCase.verifyTrue(all(capture.imu.ctxSeq == -1));
            testCase.verifyEqual( ...
                capture.diagnostics.ctxReference.unassociatedCount, ...
                numel(capture.imu.ctxSeq));
            testCase.verifyEqual( ...
                aligned.diagnostics.validCtxReferenceCount, 0);
            testCase.verifyEqual( ...
                aligned.diagnostics.missingCtxReferenceCount, 0);
            testCase.verifyTrue(all(isnan(aligned.imuToCtxIndex)));
        end

        function testReaderDetectsMissingSequences(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(0.2);
            spec.dropImuSeq = [10, 11];
            spec.dropCtxSeq = 3;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'missing.csv', spec);
            capture = ballbotCaptureRead(filePath);

            testCase.verifyEqual(capture.diagnostics.imu.missingCount, 2);
            testCase.verifyEqual(capture.diagnostics.ctx.missingCount, 1);
            testCase.verifyEqual(capture.diagnostics.footerImuCountDelta, 2);
            testCase.verifyEqual( ...
                capture.diagnostics.imu.gapBeforeSeq(1), 9);
            testCase.verifyEqual( ...
                capture.diagnostics.imu.gapAfterSeq(1), 12);
        end

        function testReaderRejectsOutOfRangeInt16(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(0.05);
            spec.forceMalformed = true;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'malformed.csv', spec);

            testCase.verifyError(@() ballbotCaptureRead(filePath), ...
                'ballbot:CaptureRead:MalformedCapture');
        end

        function testWelchPsdAndBandRmsRecoverKnownSine(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(6.0);
            spec.sineFrequency = 40;
            spec.sineAmplitude = 0.5;
            spec.noiseStd = 0.01;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'psd.csv', spec);
            capture = ballbotCaptureRead(filePath);
            options = struct('nfftWelch', 500, ...
                'nfftSpectrogram', 500);
            analysis = ballbotVibrationAnalyze(capture, options);

            testCase.verifyEqual(analysis.accelPeakFrequency(1), 40, ...
                AbsTol=1.0);
            testCase.verifyEqual(analysis.accelBandRms(3, 1), ...
                0.5/sqrt(2), AbsTol=0.03);
            testCase.verifyLessThan(analysis.accelBandRms(3, 2), 0.03);
        end

        function testAliasingEstimateFoldsKnownTone(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(6.0);
            spec.sineFrequency = 150;
            spec.sineAmplitude = 0.8;
            spec.noiseStd = 0.01;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'alias.csv', spec);
            capture = ballbotCaptureRead(filePath);
            options = struct('nfftWelch', 500, ...
                'nfftSpectrogram', 500);
            analysis = ballbotVibrationAnalyze(capture, options);

            testCase.verifyEqual( ...
                analysis.alias.accel.peakFrequency(1), 50, AbsTol=1.0);
            testCase.verifyEqual( ...
                analysis.alias.accel.aliasedRms(1), 0.8/sqrt(2), ...
                AbsTol=0.05);
        end

        function testWheelCoupledToneIsIdentified(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(8.0);
            spec.wheelRateBase = 25;
            spec.wheelRateAmplitude = 8;
            spec.wheelRateFrequency = 0.1;
            spec.wheelCoupledAmplitude = 0.4;
            spec.wheelCoupledHarmonic = 2;
            spec.noiseStd = 0.02;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'wheel_tracking.csv', spec);
            capture = ballbotCaptureRead(filePath);
            options = struct('nfftWelch', 500, ...
                'nfftSpectrogram', 500);
            analysis = ballbotVibrationAnalyze(capture, options);
            entry = analysis.wheelTracking.entries(2, :);

            testCase.verifyEqual(entry(1:3), [1, 1, 2], AbsTol=0);
            testCase.verifyGreaterThan(entry(6), 0.5);
            testCase.verifyGreaterThan(entry(7), 0.8);
            testCase.verifyGreaterThan(entry(9), 3);
        end

        function testReferenceAndReplayTiltError(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(8.0);
            spec.tiltAmplitude = 0.02;
            spec.tiltFrequency = 0.2;
            spec.noiseStd = 0.005;
            spec.gyroNoiseStd = 1.0e-5;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'attitude.csv', spec);
            capture = ballbotCaptureRead(filePath);
            reference = ballbotReferenceAttitude(capture);
            replay = ballbotEstimatorReplay(capture, reference);
            truthRoll = ballbotCaptureAnalysisTest.trueRoll( ...
                reference.time, spec.tiltAmplitude, spec.tiltFrequency);
            referenceErrorRms = ballbotCaptureAnalysisTest.rms( ...
                reference.euler(:, 1) - truthRoll);
            independentRms = ballbotCaptureAnalysisTest.tiltErrorRms( ...
                replay.estimate(:, 1:3), replay.referenceEuler);

            testCase.verifyLessThan(referenceErrorRms, 0.004);
            testCase.verifyLessThan( ...
                replay.errorSummary.tiltErrorRmsRad, 0.015);
            testCase.verifyLessThan( ...
                replay.errorSummary.tiltErrorMaxRad, 0.035);
            testCase.verifyEqual( ...
                replay.errorSummary.tiltErrorRmsRad, independentRms, ...
                AbsTol=1.0e-12);
        end

        function testPreprocessAndParameterOverrideAreApplied(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(1.0);
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'preprocess.csv', spec);
            capture = ballbotCaptureRead(filePath);
            reference = ballbotReferenceAttitude(capture);
            options = struct();
            options.parameterOverrides = { ...
                'estimator.biasMaximum', 0.01};
            options.accelFilterHz = 30;
            options.preprocessFcn = ...
                @ballbotCaptureAnalysisTest.identityPreprocess;
            replay = ballbotEstimatorReplay(capture, reference, options);

            testCase.verifyTrue(replay.customPreprocessApplied);
            testCase.verifyEqual(replay.parameters.estimator.biasMaximum, ...
                0.01, AbsTol=1.0e-15);
            testCase.verifySize(replay.estimate, ...
                [replay.diagnostics.sampleCount, 13]);
            testCase.verifyTrue(all(isfinite(replay.tiltErrorRad)));
        end

        function testReportGeneratesFiguresAndNumericTables(testCase)
            spec = ballbotCaptureAnalysisTest.defaultSpec(2.0);
            spec.sineFrequency = 40;
            spec.sineAmplitude = 0.3;
            spec.noiseStd = 0.01;
            filePath = ballbotCaptureAnalysisTest.writeSyntheticCapture( ...
                testCase.TempFolder, 'report.csv', spec);
            outputDir = fullfile(testCase.TempFolder, 'report_output');
            options = struct();
            options.analysisOptions = struct('nfftWelch', 256, ...
                'nfftSpectrogram', 128);
            report = ballbotCaptureReport(filePath, outputDir, options);

            testCase.verifyTrue(isfile(report.paths.reportMarkdown));
            testCase.verifyTrue(isfile(report.paths.summaryCsv));
            testCase.verifyTrue(isfile(report.paths.bandRmsCsv));
            testCase.verifyTrue(isfile(report.paths.aliasingCsv));
            testCase.verifyTrue(isfile(report.paths.wheelTrackingCsv));
            testCase.verifyTrue(isfile(report.paths.replayErrorCsv));
            testCase.verifyTrue(isfile(report.paths.sequenceGapsCsv));
            testCase.verifyTrue(isfile(report.paths.figures.psd));
            testCase.verifyTrue(isfile(report.paths.figures.attitudeReplay));
            testCase.verifyTrue(isfinite(report.summary.tiltErrorRmsDeg));
        end
    end

    methods (Static, Access = private)
        function spec = defaultSpec(duration)
            spec = struct();
            spec.duration = duration;
            spec.imuOdrHz = 833.333333;
            spec.contextRateHz = 200;
            spec.accelScale = 0.001;
            spec.gyroScale = 1.0e-4;
            spec.noiseStd = 0;
            spec.gyroNoiseStd = 0;
            spec.sineFrequency = 0;
            spec.sineAmplitude = 0;
            spec.sineAxis = 1;
            spec.tiltAmplitude = 0;
            spec.tiltFrequency = 0.2;
            spec.wheelRateBase = 0;
            spec.wheelRateAmplitude = 0;
            spec.wheelRateFrequency = 0.3;
            spec.wheelCoupledAmplitude = 0;
            spec.wheelCoupledHarmonic = 2;
            spec.wheelCoupledAxis = 1;
            spec.dropImuSeq = zeros(0, 1);
            spec.dropCtxSeq = zeros(0, 1);
            spec.forceMalformed = false;
            spec.unassociatedCtxSeq = false;
            spec.rngSeed = 7;
        end

        function filePath = writeSyntheticCapture(folder, name, spec)
            filePath = fullfile(folder, name);
            sampleCount = max(2, round(spec.duration*spec.imuOdrHz));
            contextCount = max(1, round(spec.duration*spec.contextRateHz));
            imuTimeIdeal = (0:sampleCount - 1).'/spec.imuOdrHz;
            ctxTimeIdeal = (0:contextCount - 1).'/spec.contextRateHz;
            randomStream = RandStream('mt19937ar', 'Seed', spec.rngSeed);
            wheelRate = zeros(contextCount, 3);
            wheelModulation = spec.wheelRateAmplitude* ...
                sin(2*pi*spec.wheelRateFrequency*ctxTimeIdeal);
            wheelRate(:, 1) = spec.wheelRateBase + wheelModulation;
            wheelRate(:, 2) = -0.8*spec.wheelRateBase + 0.7*wheelModulation;
            wheelRate(:, 3) = 0.6*spec.wheelRateBase - 0.5*wheelModulation;
            gravity = 9.80665;
            roll = spec.tiltAmplitude*sin(2*pi*spec.tiltFrequency*imuTimeIdeal);
            rollRate = spec.tiltAmplitude*2*pi*spec.tiltFrequency* ...
                cos(2*pi*spec.tiltFrequency*imuTimeIdeal);
            accel = zeros(sampleCount, 3);
            accel(:, 1) = spec.noiseStd*randn(randomStream, sampleCount, 1);
            accel(:, 2) = gravity*sin(roll) + ...
                spec.noiseStd*randn(randomStream, sampleCount, 1);
            accel(:, 3) = gravity*cos(roll) + ...
                spec.noiseStd*randn(randomStream, sampleCount, 1);
            vibration = spec.sineAmplitude* ...
                sin(2*pi*spec.sineFrequency*imuTimeIdeal);
            accel(:, spec.sineAxis) = accel(:, spec.sineAxis) + vibration;
            if spec.wheelCoupledAmplitude ~= 0
                wheelRateOnImu = interp1(ctxTimeIdeal, wheelRate(:, 1), ...
                    imuTimeIdeal, 'linear', 'extrap');
                phaseIncrement = spec.wheelCoupledHarmonic* ...
                    0.5*(wheelRateOnImu(1:end - 1) + ...
                    wheelRateOnImu(2:end)).*diff(imuTimeIdeal);
                coupledPhase = [0; cumsum(phaseIncrement)];
                accel(:, spec.wheelCoupledAxis) = ...
                    accel(:, spec.wheelCoupledAxis) + ...
                    spec.wheelCoupledAmplitude*sin(coupledPhase);
            end
            gyro = spec.gyroNoiseStd*randn(randomStream, sampleCount, 3);
            gyro(:, 1) = gyro(:, 1) + rollRate;
            accelLsb = round(accel/spec.accelScale);
            gyroLsb = round(gyro/spec.gyroScale);
            accelLsb = min(max(accelLsb, -32768), 32767);
            gyroLsb = min(max(gyroLsb, -32768), 32767);
            imuTUs = round(imuTimeIdeal*1.0e6);
            ctxTUs = round(ctxTimeIdeal*1.0e6);
            imuCtxSeq = min(max(floor(imuTimeIdeal*spec.contextRateHz), ...
                0), contextCount - 1);
            if spec.unassociatedCtxSeq
                imuCtxSeq(:) = -1;
            end

            streamTime = [imuTUs; ctxTUs];
            streamType = [ones(sampleCount, 1); 2*ones(contextCount, 1)];
            streamIndex = [(1:sampleCount).'; (1:contextCount).'];
            sortable = [streamTime, streamType, streamIndex];
            sortable = sortrows(sortable, [1, 2]);
            fid = fopen(filePath, 'w', 'n', 'UTF-8');
            if fid < 0
                error('Could not open synthetic capture for writing.');
            end
            cleanup = onCleanup(@() fclose(fid));
            fprintf(fid, 'shell prompt noise before capture\n');
            fprintf(fid, ['bbimu,begin,version=1,imu_odr_hz=%.9g,' ...
                'context_rate_hz=%.9g\n'], spec.imuOdrHz, ...
                spec.contextRateHz);
            fprintf(fid, 'bbimu,meta,accel_scale_mps2_per_lsb=%.12g\n', ...
                spec.accelScale);
            fprintf(fid, 'bbimu,meta,gyro_scale_radps_per_lsb=%.12g\n', ...
                spec.gyroScale);
            for row = 1:size(sortable, 1)
                stream = sortable(row, 2);
                index = sortable(row, 3);
                if stream == 1
                    sequence = index - 1;
                    if ~ismember(sequence, spec.dropImuSeq)
                        values = accelLsb(index, :);
                        if spec.forceMalformed && index == 1
                            values(1) = 32768;
                        end
                        fprintf(fid, ['imu,%d,%d,%d,%d,%d,%d,%d,%d,' ...
                            '%d,%d\n'], imuTUs(index), sequence, ...
                            values(1), values(2), values(3), ...
                            gyroLsb(index, 1), gyroLsb(index, 2), ...
                            gyroLsb(index, 3), 0, imuCtxSeq(index));
                    end
                else
                    sequence = index - 1;
                    if ~ismember(sequence, spec.dropCtxSeq)
                        fprintf(fid, ['ctx,%d,%d,%.12g,%.12g,%.12g,' ...
                            '%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n'], ...
                            ctxTUs(index), sequence, wheelRate(index, 1), ...
                            wheelRate(index, 2), wheelRate(index, 3), ...
                            0, 0, 0, 0, 0, 0);
                    end
                end
            end
            fprintf(fid, ['bbimu,end,samples=%d,fifo_overflow=0,' ...
                'fifo_dropped=0,control_overrun=0,i2c_error=0\n'], ...
                sampleCount);
            fprintf(fid, 'shell prompt noise after capture\n');
        end

        function value = rms(values)
            value = sqrt(mean(values.^2));
        end

        function roll = trueRoll(time, amplitude, frequency)
            roll = amplitude*sin(2*pi*frequency*time);
        end

        function rmsValue = tiltErrorRms(eulerA, eulerB)
            zA = ballbotCaptureAnalysisTest.bodyZAxisWorld(eulerA);
            zB = ballbotCaptureAnalysisTest.bodyZAxisWorld(eulerB);
            angleError = acos(min(max(sum(zA.*zB, 2), -1), 1));
            rmsValue = sqrt(mean(angleError.^2));
        end

        function zAxis = bodyZAxisWorld(euler)
            roll = euler(:, 1);
            pitch = euler(:, 2);
            yaw = euler(:, 3);
            cr = cos(roll);
            sr = sin(roll);
            cp = cos(pitch);
            sp = sin(pitch);
            cy = cos(yaw);
            sy = sin(yaw);
            zAxis = [cy.*sp.*cr + sy.*sr, ...
                sy.*sp.*cr - cy.*sr, ...
                cp.*cr];
        end

        function output = identityPreprocess(input)
            output = input;
        end
    end
end
