function reference = ballbotReferenceAttitude(capture, options)
%BALLBOTREFERENCEATTITUDE Non-causal offline reference attitude.
%   REFERENCE = BALLBOTREFERENCEATTITUDE(CAPTURE) integrates every gyro
%   sample, smooths the measured specific force with a zero-phase low-pass
%   filter, and uses the resulting accelerometer attitude as the
%   low-frequency correction of the gyro trajectory.  Because both the
%   acceleration smoothing and the correction low-pass are zero-phase, the
%   correction uses past and future samples and is non-causal by design.
%
%   The accelerometer observes roll and pitch only; yaw remains the
%   gyro-integrated angle.  The method is intended as an offline reference
%   for small/moderate tilt angles, not as a certification-grade truth
%   source during large linear acceleration.
%
%   OPTIONS fields:
%     accelCutoffHz         zero-phase accel-vector cutoff (default 5 Hz)
%     correctionCutoffHz    zero-phase correction cutoff (default 2 Hz)
%     filterHalfOrder       optional FIR half order passed to
%                           ballbotZeroPhaseLowpass
%     initialAveragingTime  acceleration averaging time for initial
%                           roll/pitch (default 0.5 s)
%     initialEuler          optional [roll pitch yaw] initial attitude
%     initialQuaternion     optional scalar-first initial quaternion
%     useLongestContiguous  restrict integration to the longest sequence
%                           gap-free interval (default false; all samples
%                           are used, with actual timestamp steps)

if nargin < 2
    options = struct();
end
defaults = struct( ...
    'accelCutoffHz', 5.0, ...
    'correctionCutoffHz', 2.0, ...
    'filterHalfOrder', [], ...
    'initialAveragingTime', 0.5, ...
    'initialEuler', [], ...
    'initialQuaternion', [], ...
    'useLongestContiguous', false);
options = mergeOptions(defaults, options);

if ~isstruct(capture) || ~isfield(capture, 'imu')
    error('ballbot:ReferenceAttitude:InvalidInput', ...
        'A capture struct from ballbotCaptureRead is required.');
end
if options.useLongestContiguous
    row0 = capture.diagnostics.imu.longestContiguousStartRow;
    row1 = capture.diagnostics.imu.longestContiguousEndRow;
else
    row0 = 1;
    row1 = numel(capture.imu.time);
end
rows = row0:row1;
time = capture.imu.time(rows);
accel = capture.imu.accel(rows, :);
gyro = capture.imu.gyro(rows, :);
sampleCount = numel(time);
if sampleCount < 2
    error('ballbot:ReferenceAttitude:InsufficientData', ...
        'At least two IMU samples are required.');
end
if any(~isfinite(accel(:))) || any(~isfinite(gyro(:)))
    error('ballbot:ReferenceAttitude:InvalidInput', ...
        'IMU samples must be finite.');
end
sampleRateHz = capture.meta.imuOdrHz;

if ~isempty(options.initialQuaternion)
    initialQuaternion = options.initialQuaternion(:).'/ ...
        norm(options.initialQuaternion(:));
elseif ~isempty(options.initialEuler)
    initialQuaternion = eulerToQuaternionRow(options.initialEuler(1), ...
        options.initialEuler(2), options.initialEuler(3));
else
    initialRows = time <= time(1) + options.initialAveragingTime;
    initialAccel = mean(accel(initialRows, :), 1);
    if norm(initialAccel) <= eps
        error('ballbot:ReferenceAttitude:InvalidInput', ...
            'Initial acceleration average is zero.');
    end
    initialRoll = atan2(initialAccel(2), initialAccel(3));
    initialPitch = atan2(-initialAccel(1), ...
        hypot(initialAccel(2), initialAccel(3)));
    initialQuaternion = eulerToQuaternionRow(initialRoll, initialPitch, 0);
end

quaternion = zeros(sampleCount, 4);
quaternion(1, :) = initialQuaternion/norm(initialQuaternion);
dtValues = diff(time);
for sampleIndex = 2:sampleCount
    dt = max(dtValues(sampleIndex - 1), 0);
    omega = 0.5*(gyro(sampleIndex - 1, :) + gyro(sampleIndex, :)).';
    omegaNorm = norm(omega);
    angle = omegaNorm*dt;
    if angle > 0
        delta = [cos(angle/2); (sin(angle/2)/omegaNorm)*omega];
    else
        delta = [1; 0; 0; 0];
    end
    nextQuaternion = quaternionMultiply( ...
        quaternion(sampleIndex - 1, :).', delta);
    quaternion(sampleIndex, :) = (nextQuaternion/ ...
        norm(nextQuaternion)).';
end

gyroEuler = zeros(sampleCount, 3);
for sampleIndex = 1:sampleCount
    gyroEuler(sampleIndex, :) = quaternionToEuler( ...
        quaternion(sampleIndex, :));
end
gyroEuler = unwrap(gyroEuler);

accelSmoothed = ballbotZeroPhaseLowpass(accel, sampleRateHz, ...
    options.accelCutoffHz, options.filterHalfOrder);
accelRoll = atan2(accelSmoothed(:, 2), accelSmoothed(:, 3));
accelPitch = atan2(-accelSmoothed(:, 1), ...
    hypot(accelSmoothed(:, 2), accelSmoothed(:, 3)));
accelEuler = [accelRoll, accelPitch, zeros(sampleCount, 1)];

rollError = wrapPi(accelRoll - gyroEuler(:, 1));
pitchError = wrapPi(accelPitch - gyroEuler(:, 2));
correction = ballbotZeroPhaseLowpass([rollError, pitchError], ...
    sampleRateHz, options.correctionCutoffHz, options.filterHalfOrder);
referenceEuler = gyroEuler;
referenceEuler(:, 1:2) = gyroEuler(:, 1:2) + correction;

referenceQuaternion = zeros(sampleCount, 4);
for sampleIndex = 1:sampleCount
    referenceQuaternion(sampleIndex, :) = eulerToQuaternionRow( ...
        referenceEuler(sampleIndex, 1), referenceEuler(sampleIndex, 2), ...
        referenceEuler(sampleIndex, 3));
end
tilt = acos(min(max(cos(referenceEuler(:, 1)).* ...
    cos(referenceEuler(:, 2)), -1), 1));

reference = struct();
reference.time = time;
reference.quaternion = referenceQuaternion;
reference.euler = referenceEuler;
reference.tilt = tilt;
reference.gyroIntegratedQuaternion = quaternion;
reference.gyroIntegratedEuler = gyroEuler;
reference.accelSmoothed = accelSmoothed;
reference.accelEuler = accelEuler;
reference.correction = correction;
reference.sampleRateHz = sampleRateHz;
reference.rangeStartRow = row0;
reference.rangeEndRow = row1;
reference.method = ['trapezoidal gyro quaternion integration + ' ...
    'zero-phase low-pass accelerometer tilt correction'];
reference.diagnostics = struct( ...
    'sampleCount', sampleCount, ...
    'duration', time(end) - time(1), ...
    'maxIntegrationStep', max(dtValues), ...
    'meanAbsCorrectionRad', mean(abs(correction), 1), ...
    'maxAbsCorrectionRad', max(abs(correction), [], 1), ...
    'initialEuler', quaternionToEuler(initialQuaternion), ...
    'accelCutoffHz', options.accelCutoffHz, ...
    'correctionCutoffHz', options.correctionCutoffHz, ...
    'sequenceMissingCount', capture.diagnostics.imu.missingCount);
end

function options = mergeOptions(defaults, options)
if isempty(options)
    options = defaults;
    return;
end
if ~isstruct(options)
    error('ballbot:ReferenceAttitude:InvalidOption', ...
        'Options must be a struct.');
end
defaultNames = fieldnames(defaults);
suppliedNames = fieldnames(options);
unknown = setdiff(suppliedNames, defaultNames);
if ~isempty(unknown)
    error('ballbot:ReferenceAttitude:InvalidOption', ...
        'Unknown option: %s', unknown{1});
end
merged = defaults;
for index = 1:numel(suppliedNames)
    merged.(suppliedNames{index}) = options.(suppliedNames{index});
end
options = merged;
end

function product = quaternionMultiply(q1, q2)
product = [q1(1)*q2(1) - q1(2)*q2(2) - q1(3)*q2(3) - q1(4)*q2(4); ...
    q1(1)*q2(2) + q1(2)*q2(1) + q1(3)*q2(4) - q1(4)*q2(3); ...
    q1(1)*q2(3) - q1(2)*q2(4) + q1(3)*q2(1) + q1(4)*q2(2); ...
    q1(1)*q2(4) + q1(2)*q2(3) - q1(3)*q2(2) + q1(4)*q2(1)];
end

function euler = quaternionToEuler(quaternion)
q = quaternion(:).'/norm(quaternion(:));
w = q(1);
x = q(2);
y = q(3);
z = q(4);
roll = atan2(2*(w*x + y*z), 1 - 2*(x^2 + y^2));
pitch = asin(min(max(2*(w*y - z*x), -1), 1));
yaw = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2));
euler = [roll, pitch, yaw];
end

function quaternion = eulerToQuaternionRow(roll, pitch, yaw)
cr = cos(roll/2);
sr = sin(roll/2);
cp = cos(pitch/2);
sp = sin(pitch/2);
cy = cos(yaw/2);
sy = sin(yaw/2);
quaternion = [cr*cp*cy + sr*sp*sy, ...
    sr*cp*cy - cr*sp*sy, ...
    cr*sp*cy + sr*cp*sy, ...
    cr*cp*sy - sr*sp*cy];
end

function wrapped = wrapPi(angle)
wrapped = atan2(sin(angle), cos(angle));
end
