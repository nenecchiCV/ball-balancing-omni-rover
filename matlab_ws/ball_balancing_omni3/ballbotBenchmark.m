function result = ballbotBenchmark(scenario, tag, ov, sampleTime, modelName)
%BALLBOTBENCHMARK Run a benchmark scenario on the rev1 model and score
%   the G-01..G-11 specification metrics.
%   result = ballbotBenchmark(scenario, tag, ov)
%     scenario: 'hold' | 'stepX' | 'yaw' | 'cycle' | 'bias' | 'moveYaw'
%     tag:      label printed in the summary line
%     ov:       cell of {dottedPath, value} parameter overrides applied
%               after the scenario preset (same convention as
%               scratch_move)
%     sampleTime: optional estimator/controller rate [s]; forwarded to
%               ballbotRev1Parameters BEFORE the scenario preset and ov
%               so every Ts-derived quantity is rebuilt consistently
%               (default [] = 5 ms / 200 Hz)
%     modelName: optional model override; default is the rev1 model.
%               The rev2 multi-rate model logs the same signal set, so
%               every metric below applies unchanged.
%
%   The returned struct carries every measured metric plus a pass flag
%   per applicable spec item; metrics whose signals are unavailable are
%   left NaN.  Runs are deterministic: parameters are regenerated and
%   interpreted MATLAB Fcn persistent state is cleared before sim.
%
%   Scenarios:
%     hold   - zero command, 5 s           -> G-01 attitude, G-08 limits
%     stepX  - 0->0.10 m/s world-X, 15 s   -> G-02 velocity settling
%     yaw    - 0->0.4 rad/s yaw, 1.5 s bounded pulse, 10 s -> G-03
%     cycle  - 3x move/stop cycles, 52 s   -> contact envelope, G-04/05
%     bias   - +0.02 rad/s yaw gyro bias, 20 s hold -> G-09/10/11
%     moveYaw- 0.15 m/s X + 0.4 rad/s yaw pulse (1 s), 10 s
%                                       -> coupled v/yaw limiter, G-02/03
%     reverse- +0.30 -> -0.30 m/s instant reversal at cruise, 16 s
%                                       -> reversalGuardSpeed, G-01/02/04/05
%     reverseMax- +-0.40 m/s instant reversals on BOTH axes, 26 s
%                                       -> survival at the app speed cap
%     moveMax- 8-direction sweep at 0.40 m/s (2.5 s legs), 25 s
%                                       -> all-direction max-speed envelope
%     yawMax - +-0.35 rad/s yaw pulses (1 s each), 10 s
%                                       -> max-rate rotation envelope
%     vibrationE1/E2/E3 - environment-class vibration holds/moves:
%       E1 continuous walking on wood, zero command, 10 s
%       E2 close walking/impacts on wood, zero command, 10 s
%       E3 E1 floor + maximum-speed self vibration, 0.35 m/s, 15 s
%       Each returns tilt estimation error, fall state, and movement
%       acceptance in result.vibration.
%
%   All runs share the realistic plant (IMU noise + shaft friction from
%   ballbotRev1Parameters/ballbotRev1PlantAugment).

if nargin < 1, scenario = 'hold'; end
if nargin < 2, tag = scenario; end
if nargin < 3, ov = {}; end
if nargin < 4, sampleTime = []; end
if nargin < 5 || isempty(modelName)
    modelName = 'ball_balancing_omni3_multibody_lqi_rev1';
end
model = modelName;
% Sequential-run isolation: persistent state inside the interpreted
% MATLAB Fcn blocks survives `clear functions` while a compiled model
% holds the functions, and silently corrupts every run after the first
% in a process (measured: identical vibrationE2 inputs survive a fresh
% run but fall at 3.2 s in every later run of the same process).
% Closing the model releases the hold so the clear below actually
% resets; the model is reloaded by the sim config at the cost of a
% recompile, which is small next to the solve.  Both rev models share
% the interpreted estimator/controller functions and the parameter build
% loads rev1 even for rev2 runs, so both must be closed; closing only
% the target model leaves the other one holding the locks and the
% corruption in place.  The runtime augmentation is re-applied below on
% every run, so discarding the in-memory models loses nothing.
for mdl = {'ball_balancing_omni3_multibody_lqi_rev1', ...
        'ball_balancing_omni3_multibody_lqi_rev2'}
    if bdIsLoaded(mdl{1})
        % The benchmark's own runtime augmentation dirties the loaded
        % model, so dirtiness alone is expected; a dirty model that is
        % open in an editor window may also hold the user's own edits.
        if strcmp(get_param(mdl{1}, 'Open'), 'on') && ...
                strcmp(get_param(mdl{1}, 'Dirty'), 'on')
            warning('ballbotBenchmark:discardingUnsavedModel', ...
                ['Closing %s without saving for run isolation; ' ...
                'unsaved edits in the open editor are discarded.'], ...
                mdl{1});
        end
        close_system(mdl{1}, 0);
    end
end
clear functions
ballbotRev1SimConfig(model);
% Overrides prefixed 'design.' are chassis-design knobs consumed BEFORE
% the geometry/gain derivations (contactLatitude, ball.radius, ...);
% they are stripped here and forwarded into the parameter build.
design = {};
keep = true(1, numel(ov));
for i = 1:numel(ov)
    pair = ov{i};
    if strncmp(pair{1}, 'design.', 7)
        design{end+1} = {pair{1}(8:end), pair{2}};
        keep(i) = false;
    end
end
ov = ov(keep);
p = ballbotRev1Parameters([], sampleTime, design);

stopTime = 5;
applyResidualGyroBias = false;
switch scenario
    case 'hold'
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0;
        stopTime = 5;
    case 'stepX'
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0.10; 0];
        p.command.yawRate = 0;
        stopTime = 15;
    case 'yaw'
        % Bounded pulse: sustained common-mode yaw pumps the ball's free
        % z-spin and the plant loses a wheel past ~0.4 rad of rotation;
        % 1.5 s at 0.4 rad/s (~0.3 rad) sits inside the measured
        % envelope (see roadmap M4 notes).
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0.4;
        p.command.yawPulseDuration = 1.5;
        stopTime = 10;
    case 'cycle'
        % defaults: 3x (12 s move + 4 s stop), profileVelocity [0.12;0].
        % Pinned yaw-free: the endurance metric tracks the translation
        % cycle only; the default profile's every-other-stop yaw bursts
        % (cycleYawEvery=2) raise tilt ~1.3 deg and would conflate the
        % score with profile shape.  Yaw scenarios cover rotation.
        p.command.cycleYawDuration = 0;
        stopTime = p.command.cycleStart + ...
            p.command.cycleCount*(p.command.cycleMoveDuration + ...
            p.command.cycleStopDuration) + 1;
    case 'bias'
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0;
        p.simulation.imuYawBias = 0.02;
        stopTime = 20;
    case 'moveYaw'
        % Simultaneous translation + yaw: the wheel-rate budget is
        % shared (sin(lat)*|v| + chassisRadius*|yawRate| <= Rw*wMotor),
        % so the pair is feasibility-limited jointly, not per axis.
        % The yaw request is a 1 s pulse: sustained yaw rotation past
        % ~0.4 rad pumps the ball z-spin past the contact margin (see
        % roadmap M4 notes), so the demo yaws inside the envelope while
        % translating continuously.
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0.15; 0];
        p.command.yawRate = 0.4;
        p.command.yawPulseDuration = 1.0;
        stopTime = 10;
    case 'reverse'
        % RC-style instantaneous +v -> -v reversal at cruise: the worst
        % command shape this plant sees (the reversed wheel servo would
        % lock against the rolling ball).  reversalGuardSpeed must
        % degrade the flip to a stop until the ball drops below the
        % stillness band.  0.30 m/s sits at the measured decel-corner
        % failure speed of the unguarded envelope; the 6.5 s first leg
        % covers the lean-capped run-up plus ~3 s of true cruise.
        % Meaningful on the rev2 model: rev1 lacks the internal-limiter
        % envelope for an instantaneous +0.30 step and tips during the
        % run-up (~1 s) with or without the guard.
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0;
        p.command.stepVelocitySchedule = [ ...
            0.5, 0.30, 0;
            7.0, -0.30, 0];
        stopTime = 16;
    case 'reverseMax'
        % Instant +-0.40 m/s reversals on BOTH axes at/above the app
        % speed cap (requests clamp to maxSpeed=0.35 in-controller)
        % cap -- the harshest legal command the link can send.  The
        % reversal guard degrades each flip to a stop; survival is the
        % acceptance criterion (measured 5/8, tilt 1.94 deg: G-01 over
        % the 1 deg gate, G-02/G-07 unsettled by design on the short
        % legs).
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0;
        p.command.stepVelocitySchedule = [ ...
            0.5,  0.40, 0;
            7.0, -0.40, 0;
            12.0, 0,     0.40;
            17.0, 0,    -0.40;
            22.0, 0,     0];
        stopTime = 26;
    case 'moveMax'
        % All-direction max-speed translation: 8 heading steps around
        % the compass requesting 0.40 m/s (clamps to the 0.35 cap),
        % 2.5 s per leg.  Legs stay short because sustained ~0.4 m/s
        % cruise was measured to run away in ~15 s on any axis (the
        % envelope limit that set maxSpeed=0.35); the 45 deg step
        % transitions are themselves RC-style command jumps.
        % Survival is the criterion (measured 6/8, tilt ~1.4 deg:
        % G-01 over the gate, G-02 unsettled on the short legs).
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0;
        s44 = 0.40/sqrt(2);
        p.command.stepVelocitySchedule = [ ...
            0.5,   0.40, 0;
            3.0,   s44,  s44;
            5.5,   0,    0.40;
            8.0,  -s44,  s44;
            10.5, -0.40, 0;
            13.0, -s44, -s44;
            15.5,  0,   -0.40;
            18.0,  s44, -s44;
            20.5,  0,    0];
        stopTime = 25;
    case 'yawMax'
        % Max-rate rotation both directions: +-0.35 rad/s rectangular
        % yaw pulses, 1 s each (~+-0.35 rad, inside the ~0.4 rad
        % z-spin envelope).  The schedule's 4th column overrides the
        % yaw command; translation stays zero so the planar channels
        % only see the spin pumped through the contact.  Survival is
        % the criterion (measured 7/8: G-03 misses because the 1 s
        % pulse ends mid-ramp; on a longer stop time the residual
        % unregulated z-spin drift additionally trips G-10).
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0;
        p.command.stepVelocitySchedule = [ ...
            0.5, 0, 0,  0.35;
            1.5, 0, 0,  0;
            3.5, 0, 0, -0.35;
            4.5, 0, 0,  0];
        stopTime = 10;
    case {'vibrationE1', 'E1', 'vibrationE2', 'E2', ...
            'vibrationE3', 'E3'}
        % Environment classes (see ballbotVibrationParameters): E1 is
        % continuous walking 1-3 m away on a wooden floor, E2 is close
        % walking/running and household impacts, and E3 is maximum-speed
        % self-excitation over the E1 floor.  E1/E2 are stationary hold
        % tests; E3 adds a 0.35 m/s move so the roller-pass and PWM
        % components are wheel-speed linked.
        if endsWith(scenario, '1')
            vibrationEnvironment = 'E1';
        elseif endsWith(scenario, '2')
            vibrationEnvironment = 'E2';
        else
            vibrationEnvironment = 'E3';
        end
        p.vibration = ballbotVibrationParameters(vibrationEnvironment);
        % The class residual gyro bias is applied to p.imu.gyroBias
        % after the overrides below (see applyResidualGyroBias).
        applyResidualGyroBias = true;
        p.command.cyclesEnabled = false;
        p.command.velocityWorld = [0; 0];
        p.command.yawRate = 0;
        stopTime = 10;
        if strcmp(vibrationEnvironment, 'E3')
            p.command.velocityWorld = [0.35; 0];
            p.command.accelerationLimit = 0.06;
            stopTime = 15;
        end
    otherwise
        error('ballbotBenchmark:unknownScenario', ...
            'unknown scenario %s', scenario);
end
for i = 1:numel(ov)
    pair = ov{i};
    if strcmp(pair{1}, 'stopTime')
        % Duration probe escape hatch: vibration acceptance needs
        % minute-scale exposure, which the nominal 10/15 s scenarios
        % do not reach.  This is not a parameter field.
        stopTime = pair{2};
        continue
    end
    f = strsplit(pair{1}, '.');
    switch numel(f)
        case 1, p.(f{1}) = pair{2};
        case 2, p.(f{1}).(f{2}) = pair{2};
        case 3, p.(f{1}).(f{2}).(f{3}) = pair{2};
        case 4, p.(f{1}).(f{2}).(f{3}).(f{4}) = pair{2};
        otherwise, error('override path too deep: %s', pair{1});
    end
end
% Vibration-corrupted calibration leaves the datasheet-level gyro bias
% uncompensated (see ballbotVibrationParameters); the correction
% deadlock plus biased open-loop integration is the dominant
% real-machine failure path.  Applying it after the overrides lets a
% sweep scale either vibration.sensorResidualGyroBias (same knob as
% fastsim) or set imu.gyroBias directly, which takes precedence.
if applyResidualGyroBias && ...
        ~any(cellfun(@(pair) strcmp(pair{1}, 'imu.gyroBias'), ov))
    p.imu.gyroBias = p.vibration.sensorResidualGyroBias;
end
% Re-apply the runtime plant augmentation AFTER overrides: ov can touch
% augment-consumed fields (payload.lateralOffset, friction flags) that
% the param build already consumed, and InitFcn will not re-run the
% augmentation when the workspace parameter set is already fresh.
ballbotRev1PlantAugment(model, p);
assignin('base', 'ballbotParams', p);
in = Simulink.SimulationInput(model);
in = in.setModelParameter('StopTime', num2str(stopTime));
in = in.setVariable('ballbotParams', p);
clear functions
out = sim(in);
% The scenario/override mutations in p (command profile, deadzone
% experiment flags, ...) must not leak into a later interactive Run:
% the model InitFcn reuses any fresh-stamped ballbotParams it finds in
% the base workspace -- and the interpreted MATLAB Fcn blocks resolve
% ballbotParams from that same base workspace, so the pre-sim assignin
% above is what actually delivers p to the model (setVariable does
% not).  Restamp the leftover AFTER the run so a direct Run sees it as
% stale and regenerates clean defaults.
p.parameterSource = "ballbotRev1Parameters-benchmark";
assignin('base', 'ballbotParams', p);
assignin('base', 'dbgOut', out);

result = struct('scenario', scenario, 'tag', tag, ...
    'stopTime', stopTime, 'spec', struct(), 'data', struct());
s = result.spec;

% --- truth channels -------------------------------------------------
rp = out.get('roverPose');            % [x y z roll pitch yaw]
bp = out.get('ballPose');             % [x y z ...]
tilt = hypot(rp.Data(:, 4), rp.Data(:, 5));
yawTrue = unwrap(rp.Data(:, 6));
tR = rp.Time;
% Assembly planar speed: the ball center translates at rolling speed.
ballVel = zeros(numel(bp.Time), 2);
ballVel(2:end, :) = diff(bp.Data(:, 1:2))./diff(bp.Time);
ballVel = movmean(ballVel, 41);       % ~smoothing over solver steps
speedTrue = hypot(ballVel(:, 1), ballVel(:, 2));
yawRateTrue = zeros(numel(tR), 1);
yawRateTrue(2:end) = diff(yawTrue)./diff(tR);
yawRateTrue = movmean(yawRateTrue, 41);

% --- command ---------------------------------------------------------
vc = out.get('velocityCommand');      % [vx vy yawRate]
cmdSpeed = hypot(vc.Data(:, 1), vc.Data(:, 2));

% --- estimates --------------------------------------------------------
es = out.get('estimatedState');       % 14-wide estimate bus (13 + unused pad)
tE = es.Time;
estTilt = hypot(es.Data(:, 1), es.Data(:, 2));
estVel = es.Data(:, 7:8);
estYawRateBody = es.Data(:, 6);

% --- actuation / contact ----------------------------------------------
wd = out.get('wheelDutyCommand');
cs = out.get('contactStatus');
n1 = out.get('wheel1NormalForce');
n2 = out.get('wheel2NormalForce');
n3 = out.get('wheel3NormalForce');
wdisp = out.get('wheelDisplacement');
wheelRateTrue = zeros(size(wdisp.Data));
wheelRateTrue(2:end, :) = diff(wdisp.Data)./diff(wdisp.Time);

% --- metrics -----------------------------------------------------------
s.G01_maxTiltDeg = rad2deg(max(tilt));
s.G01_endTiltDeg = rad2deg(tilt(end));
s.tipTime = NaN;
tipIdx = find(tilt > 0.35, 1);        % ~20 deg = past recoverable lean
if ~isempty(tipIdx), s.tipTime = tR(tipIdx); end

% G-02: settling error over the last 2 s where cmd is steady nonzero
s.G02_settleErr = NaN;
steadyMask = cmdSpeed > 0.05;
if any(steadyMask)
    lastCmdT = vc.Time(find(steadyMask, 1, 'last'));
    win = (bp.Time >= lastCmdT - 1.5) & (bp.Time <= lastCmdT);
    if any(win)
        cmdDir = vc.Data(find(steadyMask, 1, 'last'), 1:2);
        cmdDir = cmdDir/norm(cmdDir);
        vProj = ballVel(win, :)*cmdDir(:);
        cmdMag = norm(vc.Data(find(steadyMask, 1, 'last'), 1:2));
        s.G02_settleErr = mean(vProj) - cmdMag;
        s.G02_settleSpeed = mean(vProj);
    end
end

% G-03: yaw-rate settling error over the last 1.5 s of nonzero yaw cmd
s.G03_yawErr = NaN;
yawMask = abs(vc.Data(:, 3)) > 0.2;
if any(yawMask)
    lastYawT = vc.Time(find(yawMask, 1, 'last'));
    win = (tR >= lastYawT - 1.0) & (tR <= lastYawT);
    if any(win)
        s.G03_yawErr = mean(yawRateTrue(win)) - ...
            vc.Data(find(yawMask, 1, 'last'), 3);
    end
end

% G-04: three-wheel contact ratio (contactStatus cols = per-wheel flags)
wheelContact = cs.Data(:, 1:3) > 0.5;
if size(cs.Data, 2) >= 3
    s.G04_contactRatio = mean(all(wheelContact, 2));
end
% G-05: ball-ground separation time (z above nominal center height)
ballHeight = bp.Data(:, 3);
s.G05_separationTime = sum(diff(bp.Time).* ...
    double(ballHeight(1:end-1) > p.ball.radius + 1e-3));
s.G05_maxHeight = max(ballHeight);

% G-06/07: estimator errors (resample estimate onto truth grid)
estTiltOnTruth = interp1(tE, estTilt, tR, 'linear', 'extrap');
s.G06_maxEstTiltErrDeg = rad2deg(max(abs(estTiltOnTruth - tilt)));
trueVelOnEst = interp1(bp.Time, speedTrue, tE, 'linear', 'extrap');
estSpeed = hypot(estVel(:, 1), estVel(:, 2));
s.G07_rmsEstVelErr = sqrt(mean((estSpeed - trueVelOnEst).^2, ...
    'omitnan'));

% G-08: actuation limits
s.G08_maxDuty = max(abs(wd.Data(:)));
s.G08_maxWheelRate = max(abs(wheelRateTrue(:)));
s.G08_dutySaturated = any(abs(wd.Data(:)) >= 0.999);

% Vibration-environment acceptance metrics (E1/E2/E3 scenarios): tilt
% estimation error statistics, fall detection, and movement acceptance.
% Populated for every scenario so a regression table can compare rows
% directly; the values are only acceptance criteria for vibration runs.
vibRes = struct();
vibErrDeg = rad2deg(abs(estTiltOnTruth - tilt));
vibRes.tiltEstErrRmsDeg = sqrt(mean(vibErrDeg.^2, 'omitnan'));
vibRes.tiltEstErrMaxDeg = max(vibErrDeg);
vibRes.fall = ~isnan(s.tipTime);
vibRes.fallTime = s.tipTime;
vibRes.moveAccepted = NaN;
if ~isnan(s.G02_settleErr)
    vibRes.moveAccepted = abs(s.G02_settleErr) <= 0.01 && ...
        ~vibRes.fall;
end
if isfield(p, 'vibration') && isfield(p.vibration, 'environment')
    vibRes.environment = p.vibration.environment;
else
    vibRes.environment = 'E0';
end
result.vibration = vibRes;
s.VIB_tiltEstErrRmsDeg = vibRes.tiltEstErrRmsDeg;
s.VIB_tiltEstErrMaxDeg = vibRes.tiltEstErrMaxDeg;

% G-09..G-11: yaw gyro bias learning (bias scenario only)
s.G09_biasErrEnd = NaN;
s.G09_convTime = NaN;
s.G10_yawDriftDeg = NaN;
s.G11_biasMotionExcursion = NaN;
try
    yb = out.get('estimatedYawGyroBias');
    injected = p.simulation.imuYawBias;
    biasErr = injected - yb.Data;
    s.G09_biasErrEnd = biasErr(end);
    conv = find(abs(biasErr) < 0.002, 1);
    if ~isempty(conv), s.G09_convTime = yb.Time(conv); end
catch
end
% G-10: stationary yaw drift over the last 10 s -- only when the whole
% window is genuinely uncommanded (cmd speed and yaw rate ~0).
if tR(end) >= 10
    t0 = tR(end) - 10;
    cmdQuiet = all(abs(vc.Data(vc.Time >= t0, :)) < 1e-3, 'all');
    if cmdQuiet
        mask = tR >= t0;
        s.G10_yawDriftDeg = rad2deg(abs(yawTrue(find(mask, 1, 'last')) - ...
            yawTrue(find(mask, 1, 'first'))));
    end
end
result.spec = s;

% --- pass/fail ---------------------------------------------------------
pf = struct();
pf.G01 = s.G01_maxTiltDeg <= 1 && isnan(s.tipTime);
if ~isnan(s.G02_settleErr)
    pf.G02 = abs(s.G02_settleErr) <= 0.01;
end
if ~isnan(s.G03_yawErr)
    pf.G03 = abs(s.G03_yawErr) <= 0.05;
end
if isfield(s, 'G04_contactRatio')
    pf.G04 = s.G04_contactRatio >= 0.99;
end
pf.G05 = s.G05_separationTime == 0;
pf.G06 = s.G06_maxEstTiltErrDeg <= 0.5;
pf.G07 = s.G07_rmsEstVelErr <= 0.02;
pf.G08 = ~s.G08_dutySaturated;
if ~isnan(s.G09_biasErrEnd)
    pf.G09 = abs(s.G09_biasErrEnd) < 0.002;
end
if ~isnan(s.G10_yawDriftDeg)
    pf.G10 = s.G10_yawDriftDeg < 0.5;
end
result.pass = pf;

names = fieldnames(pf);
nPass = nnz(structfun(@(x) x, pf));
fprintf(['%-18s tilt=%.3fdeg tip=%s velErr=%s ' ...
    'contact=%.3f sep=%.2fs estTiltErr=%.2fdeg estVelErr=%.3f ' ...
    'duty=%.2f pass %d/%d\n'], ...
    tag, s.G01_maxTiltDeg, mat2str(s.tipTime), ...
    mat2str(s.G02_settleErr, 3), ...
    getOrNan(s, 'G04_contactRatio'), s.G05_separationTime, ...
    s.G06_maxEstTiltErrDeg, s.G07_rmsEstVelErr, s.G08_maxDuty, ...
    nPass, numel(names));
end

function v = getOrNan(s, f)
if isfield(s, f), v = s.(f); else, v = NaN; end
end
