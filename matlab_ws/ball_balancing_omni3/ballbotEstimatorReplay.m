function replay = ballbotEstimatorReplay(capture, reference, options)
%BALLBOTESTIMATORREPLAY Offline replay of ballbotEstimatorStep.
%   REPLAY = BALLBOTESTIMATORREPLAY(CAPTURE) reconstructs the nominal
%   control-rate input grid from CAPTURE, samples the high-rate IMU onto
%   that grid, runs the unmodified ballbotEstimatorStep, and compares the
%   resulting attitude with the non-causal reference attitude.
%
%   REPLAY = BALLBOTESTIMATORREPLAY(CAPTURE, REFERENCE, OPTIONS) uses a
%   precomputed ballbotReferenceAttitude result.  The second argument may
%   be omitted or replaced by OPTIONS.  OPTIONS fields are:
%     parameters           parameter struct (default ballbotParameters)
%     parameterOverrides   Nx2 cell array {'dotted.field', value}
%     preprocessFcn        function handle receiving and returning a struct
%                          with time, accel, gyro and sampleRateHz fields;
%                          applied to the high-rate IMU before decimation
%     accelFilterHz        first-order accel prefilter cutoff, 0 disables
%     gyroFilterHz         first-order gyro prefilter cutoff, 0 disables
%     filterMode           'causal' (default) or 'zero-phase'
%     imuSampleMethod      'previous' (default), 'nearest' or 'linear'
%     contextSampleMethod  missing-context fill: 'linear' (default),
%                          'previous' or 'nearest'
%     initialState         optional 14x1 estimator state
%     initialFromReference initialize attitude from the reference when
%                          initialState is empty (default true)
%
%   The replay grid is indexed by the zero-based ctx seq.  Missing context
%   rows are therefore placed at their correct nominal positions instead of
%   silently shortening time.  The estimator itself is not modified;
%   ballbotEstimatorStep persistent state is cleared before each replay.
%
%   Tilt error is the angle between the estimated and reference body z
%   axes in world coordinates.  This metric is invariant to yaw and is the
%   quantity reported as tiltErrorRmsRad/Deg and tiltErrorMaxRad/Deg.

if nargin < 2
    reference = [];
end
if nargin < 3
    options = struct();
end
if isstruct(reference) && ~isfield(reference, 'time') && ...
        nargin == 2
    options = reference;
    reference = [];
end
if isempty(reference)
    reference = ballbotReferenceAttitude(capture);
end

defaults = struct( ...
    'parameters', [], ...
    'parameterOverrides', {{}}, ...
    'preprocessFcn', [], ...
    'accelFilterHz', 0, ...
    'gyroFilterHz', 0, ...
    'filterMode', 'causal', ...
    'imuSampleMethod', 'previous', ...
    'contextSampleMethod', 'linear', ...
    'initialState', [], ...
    'initialFromReference', true);
options = mergeOptions(defaults, options);
options.filterMode = char(options.filterMode);
options.imuSampleMethod = char(options.imuSampleMethod);
options.contextSampleMethod = char(options.contextSampleMethod);
validateOptions(options);

if ~isstruct(capture) || ~isfield(capture, 'imu') || ~isfield(capture, 'ctx')
    error('ballbot:EstimatorReplay:InvalidInput', ...
        'A capture struct from ballbotCaptureRead is required.');
end
imuTime = capture.imu.time;
accelHigh = capture.imu.accel;
gyroHigh = capture.imu.gyro;
sampleRateHz = capture.meta.imuOdrHz;

if options.accelFilterHz > 0
    accelHigh = applyPrefilter(accelHigh, imuTime, sampleRateHz, ...
        options.accelFilterHz, options.filterMode);
end
if options.gyroFilterHz > 0
    gyroHigh = applyPrefilter(gyroHigh, imuTime, sampleRateHz, ...
        options.gyroFilterHz, options.filterMode);
end
preprocessInput = struct( ...
    'time', imuTime, ...
    'accel', accelHigh, ...
    'gyro', gyroHigh, ...
    'sampleRateHz', sampleRateHz);
preprocessed = preprocessInput;
customPreprocessApplied = false;
if ~isempty(options.preprocessFcn)
    preprocessed = options.preprocessFcn(preprocessInput);
    customPreprocessApplied = true;
    validatePreprocessed(preprocessed, numel(imuTime));
    if ~isfield(preprocessed, 'sampleRateHz')
        preprocessed.sampleRateHz = sampleRateHz;
    end
end

ctxSeq = capture.ctx.seq;
maxCtxSeq = max(ctxSeq);
gridSeq = (0:maxCtxSeq).';
gridTime = interp1(ctxSeq, capture.ctx.time, gridSeq, 'linear');
wheelRate = interpolateContext(ctxSeq, capture.ctx.wheelRate, gridSeq, ...
    options.contextSampleMethod);
motorCmd = interpolateContext(ctxSeq, capture.ctx.motorCmd, gridSeq, ...
    options.contextSampleMethod);
contextAttitude = interpolateContext(ctxSeq, capture.ctx.attitude, gridSeq, ...
    options.contextSampleMethod);

imuHighRate = [preprocessed.accel, preprocessed.gyro];
imuOnGrid = sampleHighRate(preprocessed.time, imuHighRate, gridTime, ...
    options.imuSampleMethod);
validRows = all(isfinite([imuOnGrid, wheelRate]), 2);
firstValid = find(validRows, 1, 'first');
lastValid = find(validRows, 1, 'last');
if isempty(firstValid)
    error('ballbot:EstimatorReplay:NoOverlappingSamples', ...
        'No context grid samples overlap the IMU time range.');
end
trimmedStartCount = firstValid - 1;
trimmedEndCount = numel(validRows) - lastValid;
rows = firstValid:lastValid;
internalInvalidCount = nnz(~validRows(rows));
if internalInvalidCount > 0
    imuOnGrid = fillInternalInvalid(imuOnGrid, validRows);
    wheelRate = fillInternalInvalid(wheelRate, validRows);
end

time = gridTime(rows);
imuSamples = imuOnGrid(rows, :);
wheelRate = wheelRate(rows, :);
motorCmd = motorCmd(rows, :);
contextAttitude = contextAttitude(rows, :);
sampleCount = numel(time);
if sampleCount < 2
    error('ballbot:EstimatorReplay:InsufficientData', ...
        'At least two replay samples are required.');
end

if isempty(options.parameters)
    parameters = ballbotParameters();
else
    parameters = options.parameters;
end
if ~isstruct(parameters) || ~isfield(parameters, 'estimator') || ...
        ~isfield(parameters.estimator, 'sampleTime')
    error('ballbot:EstimatorReplay:InvalidParameters', ...
        'parameters must contain estimator.sampleTime.');
end
parameters = applyParameterOverrides(parameters, options.parameterOverrides);

referenceEulerAll = interpolateReference(reference, time);
if any(~isfinite(referenceEulerAll(:)))
    error('ballbot:EstimatorReplay:ReferenceMismatch', ...
        'The reference attitude does not cover the replay time range.');
end

if isempty(options.initialState)
    state = ballbotEstimatorInitialState(parameters);
    if options.initialFromReference
        initialQuaternion = eulerToQuaternionRow(referenceEulerAll(1, 1), ...
            referenceEulerAll(1, 2), referenceEulerAll(1, 3));
        state(1:4) = initialQuaternion(:);
    end
else
    state = options.initialState(:);
    if numel(state) ~= 14
        error('ballbot:EstimatorReplay:InvalidInitialState', ...
            'initialState must have 14 elements.');
    end
end

clear ballbotEstimatorStep
states = zeros(sampleCount, 14);
estimates = zeros(sampleCount, 13);
diagnostics = zeros(sampleCount, 10);
for sampleIndex = 1:sampleCount
    imuVector = imuSamples(sampleIndex, :).';
    wheelVector = wheelRate(sampleIndex, :).';
    [state, estimate, estimatorDiagnostics] = ballbotEstimatorStep( ...
        state, imuVector, wheelVector, parameters);
    states(sampleIndex, :) = state.';
    estimates(sampleIndex, :) = estimate.';
    diagnostics(sampleIndex, :) = estimatorDiagnostics.';
end

estimateEuler = estimates(:, 1:3);
estimateEulerUnwrapped = unwrap(estimateEuler);
tiltError = tiltAngleError(estimateEuler, referenceEulerAll);
tiltSummary = summarizeAngleError(tiltError);
onboardTiltError = tiltAngleError(contextAttitude, referenceEulerAll);
onboardTiltSummary = summarizeAngleError(onboardTiltError);

dtMedian = median(diff(time));
sampleTimeMismatch = abs(dtMedian - parameters.estimator.sampleTime);
sampleTimeMismatchFraction = sampleTimeMismatch/ ...
    max(parameters.estimator.sampleTime, eps);

replay = struct();
replay.time = time;
replay.dtMedian = dtMedian;
replay.imu = imuSamples;
replay.wheelRate = wheelRate;
replay.motorCmd = motorCmd;
replay.contextAttitude = contextAttitude;
replay.state = states;
replay.estimate = estimates;
replay.estimatorDiagnostics = diagnostics;
replay.estimateEuler = estimateEuler;
replay.estimateEulerUnwrapped = estimateEulerUnwrapped;
replay.referenceEuler = referenceEulerAll;
replay.referenceTilt = acos(min(max(cos(referenceEulerAll(:, 1)).* ...
    cos(referenceEulerAll(:, 2)), -1), 1));
replay.tiltErrorRad = tiltError;
replay.errorSummary = tiltSummary;
replay.onboardTiltErrorRad = onboardTiltError;
replay.onboardErrorSummary = onboardTiltSummary;
replay.preprocessInput = preprocessInput;
replay.preprocessedHighRate = preprocessed;
replay.customPreprocessApplied = customPreprocessApplied;
replay.parameters = parameters;
replay.options = options;
replay.diagnostics = struct( ...
    'sampleCount', sampleCount, ...
    'gridStartSeq', rows(1) - 1, ...
    'gridEndSeq', rows(end) - 1, ...
    'trimmedStartCount', trimmedStartCount, ...
    'trimmedEndCount', trimmedEndCount, ...
    'internalInvalidCount', internalInvalidCount, ...
    'imuMissingCount', capture.diagnostics.imu.missingCount, ...
    'ctxMissingCount', capture.diagnostics.ctx.missingCount, ...
    'sampleTimeMismatch', sampleTimeMismatch, ...
    'sampleTimeMismatchFraction', sampleTimeMismatchFraction, ...
    'imuSampleMethod', options.imuSampleMethod, ...
    'filterMode', options.filterMode);
end

function options = mergeOptions(defaults, options)
if isempty(options)
    options = defaults;
    return;
end
if ~isstruct(options)
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'Options must be a struct.');
end
defaultNames = fieldnames(defaults);
suppliedNames = fieldnames(options);
unknown = setdiff(suppliedNames, defaultNames);
if ~isempty(unknown)
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'Unknown option: %s', unknown{1});
end
merged = defaults;
for index = 1:numel(suppliedNames)
    merged.(suppliedNames{index}) = options.(suppliedNames{index});
end
options = merged;
end

function validateOptions(options)
validFilterModes = {'causal', 'zero-phase'};
if ~any(strcmp(options.filterMode, validFilterModes))
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'filterMode must be causal or zero-phase.');
end
validSampleMethods = {'previous', 'nearest', 'linear'};
if ~any(strcmp(options.imuSampleMethod, validSampleMethods))
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'imuSampleMethod must be previous, nearest or linear.');
end
if ~any(strcmp(options.contextSampleMethod, validSampleMethods))
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'contextSampleMethod must be previous, nearest or linear.');
end
if ~(isscalar(options.accelFilterHz) && options.accelFilterHz >= 0) || ...
        ~(isscalar(options.gyroFilterHz) && options.gyroFilterHz >= 0)
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'Prefilter cutoffs must be nonnegative scalars.');
end
if ~isempty(options.preprocessFcn) && ~isa(options.preprocessFcn, 'function_handle')
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'preprocessFcn must be a function handle.');
end
end

function filtered = applyPrefilter(values, time, sampleRateHz, cutoffHz, mode)
if strcmp(mode, 'zero-phase')
    filtered = ballbotZeroPhaseLowpass(values, sampleRateHz, cutoffHz, []);
    return;
end
tau = 1/(2*pi*cutoffHz);
filtered = zeros(size(values));
filtered(1, :) = values(1, :);
for row = 2:size(values, 1)
    dt = max(time(row) - time(row - 1), 0);
    alpha = dt/(tau + dt);
    filtered(row, :) = filtered(row - 1, :) + ...
        alpha*(values(row, :) - filtered(row - 1, :));
end
end

function validatePreprocessed(preprocessed, expectedRows)
if ~isstruct(preprocessed) || ~isfield(preprocessed, 'time') || ...
        ~isfield(preprocessed, 'accel') || ~isfield(preprocessed, 'gyro')
    error('ballbot:EstimatorReplay:InvalidPreprocessOutput', ...
        'preprocessFcn must return time, accel and gyro fields.');
end
if numel(preprocessed.time) ~= expectedRows || ...
        size(preprocessed.accel, 1) ~= expectedRows || ...
        size(preprocessed.gyro, 1) ~= expectedRows || ...
        size(preprocessed.accel, 2) ~= 3 || size(preprocessed.gyro, 2) ~= 3
    error('ballbot:EstimatorReplay:InvalidPreprocessOutput', ...
        'preprocessFcn must preserve the sample count and 3-axis shapes.');
end
if any(diff(preprocessed.time) <= 0) || ...
        any(~isfinite(preprocessed.accel(:))) || ...
        any(~isfinite(preprocessed.gyro(:)))
    error('ballbot:EstimatorReplay:InvalidPreprocessOutput', ...
        'preprocessFcn output must be finite with strictly increasing time.');
end
end

function values = interpolateContext(seq, values, querySeq, method)
switch method
    case 'linear'
        values = interp1(seq, values, querySeq, 'linear');
    case 'nearest'
        values = interp1(seq, values, querySeq, 'nearest');
    case 'previous'
        rowBySeq = nan(max(seq) + 1, 1);
        rowBySeq(seq + 1) = (1:numel(seq)).';
        for row = 2:numel(rowBySeq)
            if isnan(rowBySeq(row))
                rowBySeq(row) = rowBySeq(row - 1);
            end
        end
        values = values(rowBySeq(querySeq + 1), :);
end
end

function sampled = sampleHighRate(time, values, queryTime, method)
sampled = interp1(time, values, queryTime, method, NaN);
end

function values = fillInternalInvalid(values, validRows)
rowNumbers = (1:size(values, 1)).';
validRows = validRows(1:size(values, 1));
values(rowNumbers, :) = interp1(rowNumbers(validRows), ...
    values(validRows, :), rowNumbers, 'linear', 'extrap');
end

function parameters = applyParameterOverrides(parameters, overrides)
if isempty(overrides)
    return;
end
if ~iscell(overrides) || size(overrides, 2) ~= 2
    error('ballbot:EstimatorReplay:InvalidOption', ...
        'parameterOverrides must be an Nx2 cell array.');
end
for row = 1:size(overrides, 1)
    dottedPath = overrides{row, 1};
    value = overrides{row, 2};
    if ~(ischar(dottedPath) || isstring(dottedPath))
        error('ballbot:EstimatorReplay:InvalidOption', ...
            'Override paths must be strings.');
    end
    parts = strsplit(char(dottedPath), '.');
    subscripts = struct('type', {}, 'subs', {});
    for partIndex = 1:numel(parts)
        subscripts(partIndex).type = '.'; %#ok<AGROW>
        subscripts(partIndex).subs = parts{partIndex}; %#ok<AGROW>
    end
    parameters = subsasgn(parameters, subscripts, value);
end
end

function referenceEuler = interpolateReference(reference, queryTime)
referenceEuler = interp1(reference.time, reference.euler, queryTime, ...
    'linear', NaN);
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

function angleError = tiltAngleError(eulerA, eulerB)
zA = bodyZAxisWorld(eulerA);
zB = bodyZAxisWorld(eulerB);
cosAngle = sum(zA.*zB, 2);
angleError = acos(min(max(cosAngle, -1), 1));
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

function summary = summarizeAngleError(angleError)
finiteError = angleError(isfinite(angleError));
if isempty(finiteError)
    summary = struct( ...
        'tiltErrorRmsRad', NaN, ...
        'tiltErrorMaxRad', NaN, ...
        'tiltErrorMeanRad', NaN, ...
        'tiltErrorFinalRad', NaN, ...
        'tiltErrorRmsDeg', NaN, ...
        'tiltErrorMaxDeg', NaN, ...
        'tiltErrorMeanDeg', NaN, ...
        'tiltErrorFinalDeg', NaN);
    return;
end
rmsValue = sqrt(mean(finiteError.^2));
maxValue = max(finiteError);
meanValue = mean(finiteError);
finalValue = finiteError(end);
summary = struct( ...
    'tiltErrorRmsRad', rmsValue, ...
    'tiltErrorMaxRad', maxValue, ...
    'tiltErrorMeanRad', meanValue, ...
    'tiltErrorFinalRad', finalValue, ...
    'tiltErrorRmsDeg', rad2deg(rmsValue), ...
    'tiltErrorMaxDeg', rad2deg(maxValue), ...
    'tiltErrorMeanDeg', rad2deg(meanValue), ...
    'tiltErrorFinalDeg', rad2deg(finalValue));
end
