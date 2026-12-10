function [nextState, estimate, diagnostics] = ballbotEstimatorStep( ...
    previousState, imu, wheelRate, p)
%BALLBOTESTIMATORSTEP IMU/derived-wheel-rate observer update.
% State: [q_WB(4); v_WB(3); omegaBall_W(3); roverMinusBall_B_xy(2);
%         gyroBiasZ; qualificationTime].
% Estimate: [roll; pitch; yaw; p; q; r; vx_W; vy_W; omegaBall_W(3);
%            roverMinusBall_B_xy(2)].
% Diagnostics: [acceleration_W(3); updatedGyroBiasZ; biasLearningEnabled;
%               updatedQualificationTime; vibrationLevel;
%               measurementNoiseMultiplier; gateRejectionRate;
%               windowStillnessQualified].
% vibrationLevel is LPF((|f|-g)^2) in (m/s^2)^2, R multiplier is
% R_eff/R0 before Huber weighting, and gateRejectionRate is the low-passed
% fraction of admissible updates rejected by the Mahalanobis gate.  These
% definitions are fixed for the later runtime-monitor work in #29.

dt = p.estimator.sampleTime;
quaternion = previousState(1:4);
velocityWorld = previousState(5:7);
ballRateWorldPrevious = previousState(8:10);
relativePositionBodyPrevious = previousState(11:12);
gyroBiasZPrevious = previousState(13);
qualificationTimePrevious = previousState(14);

specificForceBody = imu(1:3);
gyroBodyRaw = imu(4:6);
% Error-state EKF internals: 5-state covariance [delta-theta(3);
% delta-gyroBiasXY(2)] plus the filtered motion-model acceleration and
% the previous kinematic ball velocity it is differentiated from.
% Roll/pitch gyro bias is observable through the accelerometer and is
% estimated online; the YAW gyro bias stays on the qualified-stillness
% learner below (no heading reference makes it unobservable here).
persistent ekfCovariance ekfBiasXY ekfSeeded
persistent windowAccel windowGyro windowAccelNormHistory windowWheel
persistent windowIndex windowCount
windowCapacity = 256;
if isempty(windowIndex)
    windowAccel = zeros(windowCapacity, 3);
    windowGyro = zeros(windowCapacity, 3);
    windowAccelNormHistory = zeros(windowCapacity, 1);
    windowWheel = zeros(windowCapacity, 3);
    windowIndex = 1;
    windowCount = 0;
end
ekfEnabled = isfield(p.estimator, "ekf") && ...
    isfield(p.estimator.ekf, "enabled") && p.estimator.ekf.enabled;
if ekfEnabled && isempty(ekfCovariance)
    ekfBiasXY = zeros(2, 1);
    % Keep P at zero until the windowed initial seed is adopted.  This
    % prevents the gravity correction from acting on one noisy first
    % sample, while preserving the usual immediate initialization when
    % seeded below.
    seedOnStartup = isfield(p.estimator, "initialSeedEnabled") && ...
        p.estimator.initialSeedEnabled;
    if seedOnStartup
        ekfCovariance = zeros(5);
        ekfSeeded = false;
    else
        ekfCovariance = diag([ ...
            repmat(p.estimator.ekf.initTiltStd^2, 1, 3), ...
            repmat(p.estimator.ekf.initBiasStd^2, 1, 2)]);
        ekfSeeded = true;
    end
end
if ekfEnabled
    gyroBody = gyroBodyRaw - [ekfBiasXY*p.estimator.ekf.biasEnabled; ...
        gyroBiasZPrevious];
else
    gyroBody = gyroBodyRaw - [0; 0; gyroBiasZPrevious];
end

accelerationNorm = norm(specificForceBody);

% Sliding-window statistics shared by the stillness witness, initial
% seed quality check, and low-motion qualification.  Per-sample gyro
% magnitude is intentionally not used: LSM6DSO zero-rate offset alone
% can approach the old 0.02 rad/s gate.  Mean-removed gyro standard
% deviation measures vibration independent of a constant bias, while net
% wheel displacement over the window uses the encoder channel that is
% insensitive to common floor motion.  The fixed-capacity ring buffer is
% code-generation friendly and covers up to 1.28 s at 200 Hz.
windowAccel(windowIndex, :) = specificForceBody.';
windowGyro(windowIndex, :) = gyroBodyRaw.';
windowAccelNormHistory(windowIndex) = accelerationNorm;
windowWheel(windowIndex, :) = wheelRate.';
latestIndex = windowIndex;
windowIndex = windowIndex + 1;
if windowIndex > windowCapacity
    windowIndex = 1;
end
windowCount = min(windowCount + 1, windowCapacity);
qualificationWindowSamples = max(1, round( ...
    p.estimator.qualificationWindowTime/dt));
% A window longer than the ring buffer would never become ready and would
% silently disable stillness, qualification, and bias learning (e.g. a
% faster sampleTime passed to ballbotParameters).  Fail loudly instead.
if qualificationWindowSamples > windowCapacity
    error('ballbot:EstimatorStep:WindowTooLong', ...
        'qualificationWindowTime exceeds the estimator window capacity.');
end
[windowReady, windowGyroStd, windowAccelNormStd, ...
    windowWheelNetDisplacement, ~, ~, ...
    windowAccelNormMean, windowWheelZero, windowGyroMean] = ...
    estimatorWindowStatistics(windowAccel, windowGyro, ...
    windowAccelNormHistory, windowWheel, latestIndex, windowCount, ...
    qualificationWindowSamples, windowCapacity, dt);
windowWheelQuiet = windowReady && ...
    max(abs(windowWheelNetDisplacement)) <= ...
        p.estimator.qualificationWheelNetDisplacement;
windowGyroQuiet = windowReady && ...
    windowGyroStd <= p.estimator.qualificationGyroStdThreshold;
windowAccelQuiet = windowReady && ...
    windowAccelNormStd <= p.estimator.qualificationAccelNormStdThreshold;
% Stillness witness: no net encoder displacement and low mean-removed
% inertial vibration over the full window.  Shared by the legacy gated
% correction, EKF measurement-noise selection, and bias learner below.
quasiStatic = windowWheelQuiet && windowGyroQuiet && windowAccelQuiet;

% Initial attitude seed (#24): average specific force over a short window
% and adopt it only after checking the variance.  Under vibration the
% window is extended up to initialSeedMaxTime; if it never becomes quiet
% the mean is still adopted but covariance is inflated, matching the
% intended low-confidence start instead of discarding all prior attitude
% information or trusting one impulse.  The current quaternion supplies
% only yaw; roll/pitch come from the accelerometer mean.
if ekfEnabled && ~ekfSeeded
    seedWindowSamples = max(1, round( ...
        p.estimator.initialSeedWindowTime/dt));
    seedMaxSamples = max(seedWindowSamples, round( ...
        p.estimator.initialSeedMaxTime/dt));
    if seedMaxSamples > windowCapacity
        error('ballbot:EstimatorStep:SeedWindowTooLong', ...
            'initialSeedMaxTime exceeds the estimator window capacity.');
    end
    [seedReady, ~, ~, ~, seedAccelMean, seedAccelVariance] = ...
        estimatorWindowStatistics(windowAccel, windowGyro, ...
        windowAccelNormHistory, windowWheel, latestIndex, windowCount, ...
        seedWindowSamples, windowCapacity, dt);
    seedTimedOut = windowCount >= seedMaxSamples;
    seedVarianceLow = seedReady && seedAccelVariance <= ...
        p.estimator.initialSeedVarianceThreshold;
    if seedVarianceLow || seedTimedOut
        seedMean = seedAccelMean;
        if ~seedVarianceLow
            % Timed out under sustained vibration: average over the whole
            % extended window so that one burst inside the last short
            % window does not set the attitude.
            [~, ~, ~, ~, seedMean] = estimatorWindowStatistics( ...
                windowAccel, windowGyro, windowAccelNormHistory, ...
                windowWheel, latestIndex, windowCount, seedMaxSamples, ...
                windowCapacity, dt);
        end
        if norm(seedMean) > eps
            measuredUpBody = seedMean/norm(seedMean);
            seedRoll = atan2(measuredUpBody(2), measuredUpBody(3));
            seedPitch = atan2(-measuredUpBody(1), ...
                hypot(measuredUpBody(2), measuredUpBody(3)));
            eulerNow = rotationToEuler(quaternionToRotation(quaternion));
            quaternion = eulerToQuaternion(seedRoll, seedPitch, eulerNow(3));
        end
        tiltStd = p.estimator.ekf.initTiltStd;
        if ~seedVarianceLow
            tiltStd = tiltStd* ...
                p.estimator.initialSeedHighVarianceTiltScale;
        end
        ekfCovariance = diag([ ...
            repmat(tiltStd^2, 1, 3), ...
            repmat(p.estimator.ekf.initBiasStd^2, 1, 2)]);
        ekfSeeded = true;
    end
end
measurementNoiseMultiplier = 1;
if ekfEnabled
    % EKF predict: gyro integration + covariance propagation.
    % Error dynamics dTheta' = -[w]x dTheta - dB, dB' = 0.
    quaternion = integrateQuaternion(quaternion, gyroBody, dt);
    rotationWorldFromBody = quaternionToRotation(quaternion);
    stateTransition = eye(5);
    stateTransition(1:3, 1:3) = eye(3) - dt*skewMatrix(gyroBody);
    stateTransition(1:3, 4:5) = -dt*[eye(2); zeros(1, 2)];
    processNoise = diag([ ...
        repmat(p.estimator.ekf.gyroNoiseDensity^2*dt, 1, 3), ...
        repmat(p.estimator.ekf.biasRandomWalk^2*dt, 1, 2)]);
    ekfCovariance = stateTransition*ekfCovariance* ...
        stateTransition' + processNoise;
else
    rotationWorldFromBody = quaternionToRotation(quaternion);
    % Legacy gated correction: specific force points along true up
    % only when the body is not accelerating, and no gate computable
    % from the estimated attitude can be trusted during motion
    % (measured runaway: est tilt swung to +/-1.8 rad while the true
    % tilt stayed below 0.02 rad, cycle_result_g05).  Correct only
    % under the independent stillness witness.
    if abs(accelerationNorm - p.gravity) <= p.estimator.accelNormGate && ...
            quasiStatic
        measuredUpBody = specificForceBody/max(accelerationNorm, eps);
        predictedUpBody = rotationWorldFromBody'*[0; 0; 1];
        correction = p.estimator.attitudeCorrectionGain* ...
            cross(measuredUpBody, predictedUpBody);
        % Clamp the correction rate: even a legitimate gate opening
        % must not snap the attitude, because a large single-step
        % rotation outruns the controller's tilt response.  ~0.5 rad/s
        % still reconverges a 0.05 rad offset in ~0.1 s of standstill.
        maxCorrectionRate = 0.5;
        correctionMagnitude = norm(correction);
        if correctionMagnitude > maxCorrectionRate
            correction = correction* ...
                (maxCorrectionRate/correctionMagnitude);
        end
    else
        correction = zeros(3, 1);
    end
    correctedRateBody = gyroBody + correction;
    quaternion = integrateQuaternion(quaternion, correctedRateBody, dt);
    rotationWorldFromBody = quaternionToRotation(quaternion);
end

gravityWorld = [0; 0; -p.gravity];
accelerationWorld = rotationWorldFromBody*specificForceBody + gravityWorld;
velocityWorld = p.estimator.velocityLeak*velocityWorld + ...
    dt*accelerationWorld;
velocityWorld(3) = 0;

geometry = p.wheel.geometry;
normalWorld = rotationWorldFromBody*geometry.normalBody;
rollingWorld = rotationWorldFromBody*geometry.rollingBody;
wheelCenterWorld = rotationWorldFromBody*geometry.centerFromBody;
bodyRateWorld = rotationWorldFromBody*gyroBody;

% Stillness gate: when the assembly is at rest a ball on the ground
% cannot sustain rotation, so any nonzero solve at that point is
% quantization noise, not spin.  The RAW rate cannot decide this: a
% wheel rolling at ball speeds up to ~0.13 m/s turns slower than the
% ~3.7 rad/s per-sample flicker bound, so the raw-rate test fired
% during normal slow translation and halved the velocity estimate.
% Decide on a low-passed rate instead: at rest the symmetric flicker
% averages out to ~0, while sustained rolling keeps a coherent rate,
% shrinking the blind band to ~0.03 m/s.
persistent filteredWheelRateForStill
stillnessFilterTau = 0.080;
stillnessRateThreshold = 1.5;
if isfield(p.estimator, "stillnessFilterTimeConstant")
    stillnessFilterTau = p.estimator.stillnessFilterTimeConstant;
end
if isfield(p.estimator, "ballRateStillWheelRateFiltered")
    stillnessRateThreshold = p.estimator.ballRateStillWheelRateFiltered;
end
if isempty(filteredWheelRateForStill)
    filteredWheelRateForStill = wheelRate;
else
    wStill = dt/(stillnessFilterTau + dt);
    filteredWheelRateForStill = filteredWheelRateForStill + ...
        wStill*(wheelRate - filteredWheelRateForStill);
end

ballRadius = p.ball.radius;
groundRollingMatrix = [0, ballRadius, 0; ...
    -ballRadius, 0, 0; 0, 0, 0];
kinematicMatrix = zeros(3, 3);
kinematicRightSide = zeros(3, 1);
for wheelIndex = 1:3
    surfaceVelocityMatrix = groundRollingMatrix - ...
        ballRadius*skewMatrix(normalWorld(:, wheelIndex));
    kinematicMatrix(wheelIndex, :) = ...
        rollingWorld(:, wheelIndex)'*surfaceVelocityMatrix;
    wheelCenterVelocity = velocityWorld + ...
        cross(bodyRateWorld, wheelCenterWorld(:, wheelIndex));
    kinematicRightSide(wheelIndex) = ...
        rollingWorld(:, wheelIndex)'*wheelCenterVelocity - ...
        p.wheel.radiusEffective*wheelRate(wheelIndex);
end

regularization = p.estimator.kinematicRegularization;
ballRateKinematic = (kinematicMatrix'*kinematicMatrix + ...
    regularization*eye(3))\(kinematicMatrix'*kinematicRightSide);
assemblyStill = max(abs(filteredWheelRateForStill)) <= ...
    stillnessRateThreshold && ...
    windowGyroStd <= p.estimator.ballRateStillGyroRate;
% Hold-time gate shared with the stillness drain below: flag flicker at
% the blind-band edge (~0.025 m/s creep) must NOT zero the rate solve --
% that hides real ball motion from the controller (observed: payload
% build crept at ~0.02-0.04 m/s with estV ~0.005 until the lean walked
% off).  Only sustained stillness proves the solved rate is phantom.
persistent stillnessHold
if assemblyStill
    if isempty(stillnessHold)
        stillnessHold = 0;
    end
    stillnessHold = stillnessHold + dt;
else
    stillnessHold = 0;
end
drainHoldTime = 1.0;
if isfield(p.estimator, "stillVelocityDrainHoldTime")
    drainHoldTime = p.estimator.stillVelocityDrainHoldTime;
end
if stillnessHold >= drainHoldTime
    ballRateKinematic(:) = 0;
end
filterWeight = dt/(p.estimator.ballRateTimeConstant + dt);
ballRateWorld = ballRateWorldPrevious + ...
    filterWeight*(ballRateKinematic - ballRateWorldPrevious);

ballVelocityWorld = groundRollingMatrix*ballRateWorld;
if ekfEnabled
    if p.estimator.ekf.useLegacyCorrection
        % A/B experiment: run the proven legacy gated correction inside
        % the EKF predict path (covariance propagation already ran).
        % Gyro integration already happened in the predict step; here
        % the correction is integrated on top, exactly like the legacy
        % branch does.
        if abs(accelerationNorm - p.gravity) <= p.estimator.accelNormGate && ...
                quasiStatic
            measuredUpBody = specificForceBody/max(accelerationNorm, eps);
            predictedUpBody = rotationWorldFromBody'*[0; 0; 1];
            correction = p.estimator.attitudeCorrectionGain* ...
                cross(measuredUpBody, predictedUpBody);
            correctionMagnitude = norm(correction);
            if correctionMagnitude > 0.5
                correction = correction*(0.5/correctionMagnitude);
            end
        else
            correction = zeros(3, 1);
        end
        quaternion = integrateQuaternion(quaternion, correction, dt);
        rotationWorldFromBody = quaternionToRotation(quaternion);
    else
    % Motion-model acceleration (#23): use only channels independent of
    % the estimated attitude and accelerometer.  The previous relAcc term
    % redifferentiated velocityWorld, which itself integrates the
    % attitude-corrected accelerometer, so the prediction was partially
    % self-referential.  Wheel angular acceleration is inverted through
    % the planar wheel kinematics in body coordinates; the chassis-yaw
    % component is removed before the least-squares inverse.  The IMU
    % lever-arm sway uses the actual sensor mounting height rather than
    % the mass-geometry reference.  The prediction remains an
    % admissibility witness only and is not injected into the residual.
    persistent ekfGyroDotBody ekfPrevGyroBody
    if isempty(ekfGyroDotBody)
        ekfGyroDotBody = zeros(3, 1);
        ekfPrevGyroBody = gyroBody;
    end
    gyroDotRaw = (gyroBody - ekfPrevGyroBody)/dt;
    ekfPrevGyroBody = gyroBody;
    gyroDotWeight = dt/(p.estimator.ekf.gyroDotFilterTimeConstant + dt);
    ekfGyroDotBody = ekfGyroDotBody + gyroDotWeight*( ...
        gyroDotRaw - ekfGyroDotBody);

    persistent ekfWheelAlpha ekfWheelSlew ekfPrevWheelRate
    if isempty(ekfWheelAlpha)
        ekfWheelAlpha = zeros(3, 1);
        ekfWheelSlew = 0;
        ekfPrevWheelRate = wheelRate;
    end
    wheelAlphaRaw = (wheelRate - ekfPrevWheelRate)/dt;
    wheelSlewRaw = max(abs(wheelAlphaRaw));
    ekfPrevWheelRate = wheelRate;
    accelTau = p.estimator.ekf.accelFilterTimeConstant;
    accelWeight = dt/(accelTau + dt);
    ekfWheelAlpha = ekfWheelAlpha + accelWeight*( ...
        wheelAlphaRaw - ekfWheelAlpha);
    slewWeight = dt/(p.estimator.ekf.wheelSlewFilterTimeConstant + dt);
    ekfWheelSlew = ekfWheelSlew + slewWeight*(wheelSlewRaw - ekfWheelSlew);

    rollingXY = geometry.rollingBody(1:2, :).';
    yawWheelAlpha = (p.rover.chassisRadius/p.wheel.radiusEffective)* ...
        ekfGyroDotBody(3)*ones(3, 1);
    translationWheelAlpha = ekfWheelAlpha - yawWheelAlpha;
    encoderAccelBodyXY = ...
        -(p.wheel.radiusEffective/sin(p.wheel.contactLatitude))* ...
        pinv(rollingXY)*translationWheelAlpha;
    imuSwayBody = p.rover.imuAboveBall* ...
        [ekfGyroDotBody(2); -ekfGyroDotBody(1); 0];
    accelPredictionBody = [encoderAccelBodyXY; 0] + imuSwayBody;

    % Translation acceleration, mean-removed window vibration, and fast
    % wheel slew are independent witnesses.  The raw instantaneous gyro
    % magnitude is deliberately absent: sensor zero-rate offset is not a
    % motion signature.
    inertialNow = norm(accelPredictionBody) <= p.estimator.ekf.accelGate && ...
        windowReady && ...
        windowGyroStd <= p.estimator.ekf.gyroRateGate && ...
        ekfWheelSlew <= p.estimator.ekf.wheelSlewGate;
    % Debounce on BOTH inertia witnesses: even instant witnesses admit
    % a ~0.2 s blind window at a ramp onset before the rate builds,
    % and the raw quasiStatic test flickers true inside the calm gaps
    % of an active wobble -- phantom-tilt residuals leaked through
    % exactly those windows (measured: est pulled to ~0.4-0.5x true
    % through every leg, then the tilt ran away; gating without the
    % debounce still fell at 8 s).  Requiring quiet to hold
    % continuously for settleTime before updates resume closes every
    % transient leak; cruise legs and parking stay quiet for seconds,
    % so in-motion corrections still flow -- the EKF gain over the
    % rest-only corrector.
    persistent inertialHold
    if isempty(inertialHold)
        inertialHold = 0;
    end
    if quasiStatic || inertialNow
        inertialHold = inertialHold + dt;
    else
        inertialHold = 0;
    end
    updateAllowed = inertialHold >= p.estimator.ekf.inertialSettleTime;
    if quasiStatic
        modelVar = p.estimator.ekf.modelSigmaStatic^2;
    else
        modelVar = p.estimator.ekf.modelSigmaMove^2;
    end
    expectedForceWorld = -gravityWorld;   % pure gravity (a ~ 0)
    predictedForceBody = rotationWorldFromBody'*expectedForceWorld;
    residual = specificForceBody - predictedForceBody;
    % H = d f / d [dTheta; dB]: with q_true = q ⊗ dq(dTheta) the
    % specific-force sensitivity is [h]x on attitude and zero on bias.
    measurementJacobian = [skewMatrix(predictedForceBody), ...
        zeros(3, 2)];
    accelVar = (p.estimator.ekf.accelNoiseDensity* ...
        sqrt(1/(2*dt)))^2;
    baseMeasurementNoise = accelVar + modelVar;

    % Vibration level is attitude independent because the vector norm is
    % invariant under rotation.  It adapts R before any direction-dependent
    % residual is interpreted as attitude error.
    persistent vibrationNormLpf gateRejectionRateLpf
    if isempty(vibrationNormLpf)
        vibrationNormLpf = 0;
        gateRejectionRateLpf = 0;
    end
    vibrationDeviation = (accelerationNorm - p.gravity)^2;
    vibrationWeight = dt/(p.estimator.ekf.vibrationNormTimeConstant + dt);
    vibrationNormLpf = vibrationNormLpf + vibrationWeight*( ...
        vibrationDeviation - vibrationNormLpf);
    adaptiveNoise = p.estimator.ekf.adaptiveRGain*vibrationNormLpf;
    measurementNoiseScalar = baseMeasurementNoise + adaptiveNoise;
    measurementNoiseScalar = min(measurementNoiseScalar, ...
        baseMeasurementNoise*p.estimator.ekf.adaptiveRMaxMultiplier);
    measurementNoiseMultiplier = measurementNoiseScalar/ ...
        max(baseMeasurementNoise, eps);

    measurementNoiseBaseMatrix = measurementNoiseScalar*eye(3);
    innovationCovBase = measurementJacobian*ekfCovariance* ...
        measurementJacobian' + measurementNoiseBaseMatrix;
    mahalanobisSquared = residual'*(innovationCovBase\residual);
    normalizedInnovation = sqrt(max(mahalanobisSquared, 0));

    % Huber-type continuous weighting.  Inside gamma the measurement is
    % unchanged; outside it the effective covariance is inflated in
    % inverse proportion to the normalized innovation, avoiding the hard
    % gain discontinuity of a norm gate while still bounding influence.
    huberWeight = 1;
    if normalizedInnovation > p.estimator.ekf.huberGamma
        huberWeight = p.estimator.ekf.huberGamma/ ...
            max(normalizedInnovation, eps);
    end
    measurementNoise = measurementNoiseBaseMatrix/max(huberWeight, eps);
    innovationCov = measurementJacobian*ekfCovariance* ...
        measurementJacobian' + measurementNoise;

    % Mahalanobis/chi-square gate: the distance is dimensionless and
    % follows the adapted covariance, unlike the former fixed norm gate.
    % 16.266 is the chi-square 99.9% quantile for three degrees of
    % freedom, so normal vibration is down-weighted rather than rejected;
    % only shocks/faults far outside the model are discarded.
    updateAdmissible = mahalanobisSquared <= p.estimator.ekf.mahalanobisGate;
    rejectedAdmissibleUpdate = updateAllowed && ~updateAdmissible;
    if updateAllowed
        rejectionWeight = dt/( ...
            p.estimator.ekf.gateRejectionRateTimeConstant + dt);
        gateRejectionRateLpf = gateRejectionRateLpf + rejectionWeight*( ...
            double(rejectedAdmissibleUpdate) - gateRejectionRateLpf);
    end

    if updateAllowed && updateAdmissible && ekfSeeded
        kalmanGain = ekfCovariance*measurementJacobian'/ ...
            innovationCov;
        deltaState = kalmanGain*residual;
        % Per-update tilt clamp: a large residual is legitimate here
        % (the debounced quiet window can open with a real ~0.1 rad
        % backlog), but a single 0.2+ rad snap still outruns the
        % controller's tilt response.  Bounded steps reconverge a 0.1 rad
        % error in ~4 samples of quiet.
        tiltStepNorm = norm(deltaState(1:3));
        tiltStepLimit = p.estimator.ekf.maxTiltStep;
        if tiltStepNorm > tiltStepLimit
            deltaState(1:3) = deltaState(1:3)* ...
                (tiltStepLimit/tiltStepNorm);
        end
        % Inject the attitude correction (multiplicative, small-angle
        % quat), absorb the bias increment, Joseph-form covariance.
        deltaQuat = [1; 0.5*deltaState(1:3)];
        deltaQuat = deltaQuat/norm(deltaQuat);
        quaternion = quaternionMultiply(quaternion, deltaQuat);
        ekfBiasXY = ekfBiasXY + ...
            deltaState(4:5)*p.estimator.ekf.biasEnabled;
        identityKH = eye(5) - kalmanGain*measurementJacobian;
        ekfCovariance = identityKH*ekfCovariance*identityKH' + ...
            kalmanGain*measurementNoise*kalmanGain';
        % Small covariance floor only: gyro process noise now carries the
        % bandwidth needed for real motion.  The former 5 mrad floor made
        % vibration injection dominate the gravity reference and is not
        % restored (#23).
        for diagIndex = 1:3
            ekfCovariance(diagIndex, diagIndex) = max( ...
                ekfCovariance(diagIndex, diagIndex), ...
                p.estimator.ekf.tiltVarFloor);
        end
        rotationWorldFromBody = quaternionToRotation(quaternion);
    end
    end
end
% Velocity anchor: the accel-integrated rover velocity drifts because no
% channel corrects it during motion (a small sustained accel bias
% integrates to ~0.3 m/s over a move leg -- observed).  The
% wheel-derived ball velocity is an independent physical measurement,
% and the rover-ball relative speed is bounded to ~0.05 m/s while the
% contacts hold, so pulling velocityWorld toward ballVelocityWorld
% drains the integrator bias without hiding real relative motion.
anchorMinSpeed = 0.05;
if isfield(p.estimator, "velocityAnchorMinSpeed")
    anchorMinSpeed = p.estimator.velocityAnchorMinSpeed;
end
% Stillness drain: wheels at rest roll nothing, so a still assembly has
% zero world velocity -- any nonzero velocityWorld while assemblyStill
% holds is pure integrator bias (observed: -0.54 m/s phantom while the
% rover sat parked).  Decay it fast; the filtered stillness test is
% blind only below ~0.03 m/s, which this drain rate also caps.
% Hold-time gate: the blind band's EDGE is exploitable -- the assembly
% creeping at ~0.025 m/s sits exactly on the filtered-rate threshold,
% flickers the stillness flag, and the drain then hides the real motion
% (observed: a parked payload build crept for seconds with estV ~0.005
% vs true 0.025 until the lean walked off).  Requiring ~1 s of
% CONTINUOUS stillness keeps the phantom-bias cleanup intact while any
% genuine creep keeps interrupting the timer and stays visible to the
% velocity loop.  stillnessHold/drainHoldTime are maintained with the
% ball-rate zeroing above.
if stillnessHold >= drainHoldTime
    drainTau = 0.1;
    if isfield(p.estimator, "stillVelocityDrainTimeConstant")
        drainTau = p.estimator.stillVelocityDrainTimeConstant;
    end
    velocityWorld(1:2) = velocityWorld(1:2)*(drainTau/(drainTau + dt));
elseif isfield(p.estimator, "velocityAnchorTimeConstant") && ...
        p.estimator.velocityAnchorTimeConstant > 0 && ...
        norm(ballVelocityWorld) > anchorMinSpeed
    anchorWeight = dt/(p.estimator.velocityAnchorTimeConstant + dt);
    velocityWorld(1:2) = velocityWorld(1:2) + ...
        anchorWeight*(ballVelocityWorld(1:2) - velocityWorld(1:2));
end
relativeVelocityWorld = velocityWorld - ballVelocityWorld;
yaw = rotationToEuler(rotationWorldFromBody);
rotationWorldFromYaw = [cos(yaw(3)), -sin(yaw(3)); ...
    sin(yaw(3)), cos(yaw(3))];
relativePositionWorldPrevious = rotationWorldFromYaw* ...
    relativePositionBodyPrevious;
relativePositionWorld = p.estimator.relativePositionLeak* ...
    relativePositionWorldPrevious + dt*relativeVelocityWorld(1:2);
% Physical bound: the rover cannot be further from the ball than the
% ball radius plus the contact latitude sag -- a larger estimate is
% always integrator windup, and unbounded values poison every relPos
% consumer.
relativePositionNorm = norm(relativePositionWorld);
if relativePositionNorm > p.estimator.relativePositionLimit
    relativePositionWorld = relativePositionWorld* ...
        (p.estimator.relativePositionLimit/relativePositionNorm);
end
relativePositionBody = rotationWorldFromYaw'*relativePositionWorld;

qualifiedPreviously = qualificationTimePrevious >= ...
    p.estimator.biasQualificationTime;
if qualifiedPreviously
    thresholdScale = p.estimator.biasQualificationHysteresis;
else
    thresholdScale = 1;
end

% Low-motion qualification uses the same window statistics as the
% stillness witness.  A constant gyro offset is removed by the window
% mean and therefore no longer consumes the qualification budget.  When
% a complete quiet window is first observed, the qualification timer is
% credited with the full window length: the statistic itself proves that
% the entire trailing window was quiet, so restarting from zero would
% double-count the debounce and postpone START unnecessarily.
wheelNetLow = windowReady && windowWheelZero && ...
    max(abs(windowWheelNetDisplacement)) <= ...
        thresholdScale*p.estimator.qualificationWheelNetDisplacement;
gyroStdLow = windowReady && windowGyroStd <= thresholdScale* ...
    p.estimator.qualificationGyroStdThreshold;
accelNormStdLow = windowReady && windowAccelNormStd <= thresholdScale* ...
    p.estimator.qualificationAccelNormStdThreshold;
accelNormMeanLow = windowReady && ...
    abs(windowAccelNormMean - p.gravity) <= thresholdScale* ...
        p.estimator.biasAccelNormThreshold;
% Mean-removed std cannot see a steady rotation (e.g. the assembly being
% turned by hand in STANDBY without wheel motion).  Keep the yaw-rate
% consistency gate on the window MEAN relative to the current bias, so
% vibration still averages out but a constant yaw rate beyond the bias
% range is never learned as bias.
yawMeanLow = windowReady && ...
    abs(windowGyroMean(3) - gyroBiasZPrevious) <= thresholdScale* ...
        p.estimator.biasYawRateThreshold;
qualificationCandidate = wheelNetLow && gyroStdLow && accelNormStdLow && ...
    accelNormMeanLow && yawMeanLow;

if qualificationCandidate
    if qualificationTimePrevious == 0
        qualificationTime = min(p.estimator.qualificationWindowTime, ...
            p.estimator.biasQualificationTime);
    else
        qualificationTime = min(qualificationTimePrevious + dt, ...
            p.estimator.biasQualificationTime);
    end
else
    qualificationTime = 0;
end

biasLearningEnabled = qualificationCandidate && qualifiedPreviously;
biasFilterWeight = dt/(p.estimator.biasTimeConstant + dt);
biasUpdate = double(biasLearningEnabled)*biasFilterWeight* ...
    (gyroBodyRaw(3) - gyroBiasZPrevious);
biasUpdateLimit = p.estimator.biasMaximumUpdatePerSample;
biasUpdate = min(max(biasUpdate, -biasUpdateLimit), biasUpdateLimit);
gyroBiasZ = gyroBiasZPrevious + biasUpdate;
gyroBiasZ = min(max(gyroBiasZ, -p.estimator.biasMaximum), ...
    p.estimator.biasMaximum);

nextState = [quaternion; velocityWorld; ballRateWorld; ...
    relativePositionBody; gyroBiasZ; qualificationTime];
estimate = [yaw; gyroBody; velocityWorld(1:2); ballRateWorld; ...
    relativePositionBody];
if ekfEnabled && ~isempty(vibrationNormLpf)
    vibrationLevelOutput = vibrationNormLpf;
    measurementNoiseMultiplierOutput = measurementNoiseMultiplier;
    gateRejectionRateOutput = gateRejectionRateLpf;
else
    vibrationLevelOutput = 0;
    measurementNoiseMultiplierOutput = 1;
    gateRejectionRateOutput = 0;
end
diagnostics = [accelerationWorld; gyroBiasZ; ...
    double(biasLearningEnabled); qualificationTime; ...
    vibrationLevelOutput; measurementNoiseMultiplierOutput; ...
    gateRejectionRateOutput; double(qualificationCandidate)];
end

function matrix = skewMatrix(vector)
matrix = [0, -vector(3), vector(2); ...
    vector(3), 0, -vector(1); ...
    -vector(2), vector(1), 0];
end

function product = quaternionMultiply(q1, q2)
% Hamilton product q1 ⊗ q2 for [w; x; y; z] quaternions: applies the
% q2 rotation in the q1 frame (error-state injection uses nominal ⊗ delta).
product = [q1(1)*q2(1) - q1(2)*q2(2) - q1(3)*q2(3) - q1(4)*q2(4); ...
    q1(1)*q2(2) + q1(2)*q2(1) + q1(3)*q2(4) - q1(4)*q2(3); ...
    q1(1)*q2(3) - q1(2)*q2(4) + q1(3)*q2(1) + q1(4)*q2(2); ...
    q1(1)*q2(4) + q1(2)*q2(3) - q1(3)*q2(2) + q1(4)*q2(1)];
end

function nextQuaternion = integrateQuaternion(quaternion, rate, dt)
omegaMatrix = [0, -rate(1), -rate(2), -rate(3); ...
    rate(1), 0, rate(3), -rate(2); ...
    rate(2), -rate(3), 0, rate(1); ...
    rate(3), rate(2), -rate(1), 0];
nextQuaternion = quaternion + 0.5*dt*omegaMatrix*quaternion;
nextQuaternion = nextQuaternion/max(norm(nextQuaternion), eps);
end

function rotation = quaternionToRotation(quaternion)
quaternion = quaternion/max(norm(quaternion), eps);
w = quaternion(1);
x = quaternion(2);
y = quaternion(3);
z = quaternion(4);
rotation = [1 - 2*(y^2 + z^2), 2*(x*y - z*w), 2*(x*z + y*w); ...
    2*(x*y + z*w), 1 - 2*(x^2 + z^2), 2*(y*z - x*w); ...
    2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x^2 + y^2)];
end

function euler = rotationToEuler(rotation)
pitch = asin(min(max(-rotation(3, 1), -1), 1));
roll = atan2(rotation(3, 2), rotation(3, 3));
yaw = atan2(rotation(2, 1), rotation(1, 1));
euler = [roll; pitch; yaw];
end

function [ready, gyroStd, accelNormStd, wheelNetDisplacement, accelMean, ...
    accelVariance, accelNormMean, wheelZero, gyroMean] = ...
    estimatorWindowStatistics(windowAccel, windowGyro, ...
    windowAccelNormHistory, windowWheel, latestIndex, sampleCount, ...
    windowSamples, capacity, dt)
%ESTIMATORWINDOWSTATISTICS Statistics over the newest circular samples.
ready = sampleCount >= windowSamples;
gyroStd = inf;
accelNormStd = inf;
wheelNetDisplacement = inf(1, 3);
accelMean = zeros(3, 1);
accelVariance = inf;
accelNormMean = inf;
wheelZero = false;
gyroMean = inf(3, 1);
if ~ready
    return;
end
indices = latestIndex:-1:latestIndex - windowSamples + 1;
indices = mod(indices - 1, capacity) + 1;
gyroWindow = windowGyro(indices, :);
accelWindow = windowAccel(indices, :);
accelNormWindow = windowAccelNormHistory(indices);
wheelWindow = windowWheel(indices, :);
gyroStd = sqrt(sum(var(gyroWindow, 0, 1)));
gyroMean = mean(gyroWindow, 1).';
accelNormStd = std(accelNormWindow, 0, 1);
accelNormMean = mean(accelNormWindow);
wheelNetDisplacement = sum(wheelWindow, 1)*dt;
wheelZero = ~any(wheelWindow(:) ~= 0);
accelMean = mean(accelWindow, 1).';
accelVariance = sum(var(accelWindow, 0, 1));
end

function quaternion = eulerToQuaternion(roll, pitch, yaw)
% ZYX Euler to [w; x; y; z], matching rotationToEuler above.
cr = cos(roll/2);
sr = sin(roll/2);
cp = cos(pitch/2);
sp = sin(pitch/2);
cy = cos(yaw/2);
sy = sin(yaw/2);
quaternion = [cr*cp*cy + sr*sp*sy; ...
    sr*cp*cy - cr*sp*sy; ...
    cr*sp*cy + sr*cp*sy; ...
    cr*cp*sy - sr*sp*cy];
end
