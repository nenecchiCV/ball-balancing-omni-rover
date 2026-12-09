function [imu, state, info] = ballbotImuMultirateStep(idealImu, ...
    rotationWorldFromBody, wheelDisplacement, controlSampleTime, p, state)
%BALLBOTIMUMULTIRATESTEP One 200 Hz read of the multi-rate IMU model.
%   [imu, state] = BALLBOTIMUMULTIRATESTEP(idealImu,
%   rotationWorldFromBody, wheelDisplacement, controlSampleTime, p,
%   state) integrates the IMU input path at p.imu.odrHz and returns one
%   control-rate sample.  idealImu is [specificForceBody; gyroBody] at
%   the current control sample, rotationWorldFromBody maps body vectors
%   to the world frame, and wheelDisplacement is the three wheel angles
%   [rad] used by the self-excited roller-pass model.
%
%   The internal chain is: linear interpolation of the control-rate
%   ideal measurement across the control interval, additive mechanical
%   disturbance, base-excited structural resonance, configurable
%   accelerometer/gyro low-pass filters, output noise, quantization, and
%   finally either latest-value polling or FIFO mean/coefficient
%   decimation.  STATE is a plain struct so the model can be driven
%   explicitly in tests; ballbotImuFromJoint owns the persistent instance
%   used inside Simulink.

if nargin < 6
    state = [];
end
idealImu = idealImu(:);
wheelDisplacement = wheelDisplacement(:);
if numel(wheelDisplacement) < 3
    wheelDisplacement = [wheelDisplacement; ...
        zeros(3 - numel(wheelDisplacement), 1)];
end

if isempty(state)
    state = initialState(idealImu, wheelDisplacement, ...
        controlSampleTime, p);
end

state.time = state.time + controlSampleTime;
intervalEnd = state.time;
intervalStart = intervalEnd - controlSampleTime;
odrHz = p.imu.odrHz;
odrSampleTime = 1/odrHz;
sampleCount = 0;
latestComponents = struct('floorAccelWorld', zeros(3, 1));

while state.nextOdrIndex/odrHz <= intervalEnd + 1.0e-12
    internalTime = max(0, state.nextOdrIndex/odrHz);
    if controlSampleTime > 0
        blend = min(max((internalTime - intervalStart)/ ...
            controlSampleTime, 0), 1);
    else
        blend = 1;
    end
    baseImu = state.prevIdealImu + ...
        blend*(idealImu - state.prevIdealImu);
    internalWheelDisplacement = state.prevWheelDisplacement + ...
        blend*(wheelDisplacement - state.prevWheelDisplacement);
    wheelRate = (wheelDisplacement - state.prevWheelDisplacement)/ ...
        controlSampleTime;

    [sampleSpec, sampleGyro, state, components] = internalSample( ...
        baseImu(1:3), baseImu(4:6), internalTime, ...
        rotationWorldFromBody, internalWheelDisplacement, wheelRate, ...
        odrSampleTime, p, state);
    state.fifoSpec(end + 1, :) = sampleSpec.'; %#ok<AGROW>
    state.fifoGyro(end + 1, :) = sampleGyro.'; %#ok<AGROW>
    sampleCount = sampleCount + 1;
    latestComponents = components;
    state.nextOdrIndex = state.nextOdrIndex + 1;
end

if sampleCount == 0
    imu = state.latest;
else
    [specOut, gyroOut] = acquireOutput(state.fifoSpec, ...
        state.fifoGyro, p.imu);
    imu = [specOut; gyroOut];
end
state.latest = imu;
state.prevIdealImu = idealImu;
state.prevWheelDisplacement = wheelDisplacement;
state.fifoSpec = zeros(0, 3);
state.fifoGyro = zeros(0, 3);

info = struct( ...
    'time', intervalEnd, ...
    'odrSampleCount', sampleCount, ...
    'floorAccelWorld', latestComponents.floorAccelWorld);
end

function state = initialState(idealImu, wheelDisplacement, ...
    controlSampleTime, p)
%INITIALSTATE State for one independent sensor stream.
playback = [];
if isfield(p, 'vibration') && isfield(p.vibration, 'playback') && ...
        p.vibration.playback.enabled
    playback = ballbotVibrationPlaybackData(p.vibration.playback);
end
broadbandSeed = 0;
if isfield(p, 'vibration') && isfield(p.vibration, 'broadband')
    broadbandSeed = p.vibration.broadband.seed;
end
state = struct( ...
    'time', -controlSampleTime, ...
    'nextOdrIndex', 0, ...
    'prevIdealImu', idealImu, ...
    'prevWheelDisplacement', wheelDisplacement, ...
    'structurePosition', zeros(3, 1), ...
    'structureVelocity', zeros(3, 1), ...
    'structureInitialized', false, ...
    'accelFilterState', zeros(0, 3), ...
    'gyroFilterState', zeros(0, 3), ...
    'fifoSpec', zeros(0, 3), ...
    'fifoGyro', zeros(0, 3), ...
    'latest', idealImu, ...
    'playback', playback, ...
    'noiseStream', RandStream('Threefry', 'Seed', p.imu.noiseSeed), ...
    'vibrationStream', RandStream('Threefry', 'Seed', broadbandSeed));
end

function [specOut, gyroOut, state, components] = internalSample( ...
    baseSpec, baseGyro, time, rotationWorldFromBody, ...
    wheelDisplacement, wheelRate, odrSampleTime, p, state)
%INTERNALSAMPLE Disturbance, structural path, filters, noise, quantization.
vibration = p.vibration;
[playbackAccel, playbackGyro, ~] = ballbotVibrationPlaybackSample( ...
    time, state.playback);
floorAccelWorld = ballbotFloorVibrationAccel(time, vibration, ...
    state.playback);
floorAccelBody = rotationWorldFromBody.'*floorAccelWorld;

legacyAccel = zeros(3, 1);
if isfield(p.imu, 'vibrationAmplitude') && ...
        p.imu.vibrationAmplitude > 0
    legacyAccel = p.imu.vibrationAxis(:)*p.imu.vibrationAmplitude* ...
        sin(2*pi*p.imu.vibrationFrequencyHz*time);
end
selfAccel = ballbotSelfVibrationAccel(time, wheelDisplacement, ...
    wheelRate, vibration);
broadbandAccel = zeros(3, 1);
if vibration.broadband.enabled && ...
        vibration.broadband.noiseDensity > 0
    broadbandSigma = vibration.broadband.noiseDensity/ ...
        sqrt(2*odrSampleTime);
    broadbandAccel = broadbandSigma* ...
        randn(state.vibrationStream, 3, 1);
end

specInput = baseSpec + floorAccelBody + legacyAccel + selfAccel + ...
    broadbandAccel + playbackAccel;
gyroInput = baseGyro + playbackGyro;

specFiltered = specInput;
if vibration.structure.enabled
    for axis = 1:3
        frequencyHz = vibration.structure.frequencyHz(axis);
        omega = 2*pi*frequencyHz;
        if ~state.structureInitialized
            state.structurePosition(axis) = -specInput(axis)/omega^2;
            state.structureVelocity(axis) = 0;
            specFiltered(axis) = specInput(axis);
        else
            [state.structurePosition(axis), ...
                state.structureVelocity(axis), specFiltered(axis)] = ...
                ballbotBaseExcitedSecondOrderStep( ...
                state.structurePosition(axis), ...
                state.structureVelocity(axis), specInput(axis), ...
                odrSampleTime, frequencyHz, ...
                vibration.structure.Q(axis));
        end
    end
    state.structureInitialized = true;
end

[specFiltered, state.accelFilterState] = lowpass3(specFiltered, ...
    state.accelFilterState, odrSampleTime, ...
    p.imu.accelLowPassEnabled, p.imu.accelLowPassCutoffHz, ...
    p.imu.lowPassOrder);
[gyroFiltered, state.gyroFilterState] = lowpass3(gyroInput, ...
    state.gyroFilterState, odrSampleTime, ...
    p.imu.gyroLowPassEnabled, p.imu.gyroLowPassCutoffHz, ...
    p.imu.lowPassOrder);
specFiltered = specFiltered + p.imu.accelBias(:);
gyroFiltered = gyroFiltered + p.imu.gyroBias(:);

if p.imu.accelNoiseDensity > 0
    specFiltered = specFiltered + ...
        p.imu.accelNoiseDensity/sqrt(2*odrSampleTime)* ...
        randn(state.noiseStream, 3, 1);
end
if p.imu.gyroNoiseDensity > 0
    gyroFiltered = gyroFiltered + ...
        p.imu.gyroNoiseDensity/sqrt(2*odrSampleTime)* ...
        randn(state.noiseStream, 3, 1);
end
if p.imu.accelQuantum > 0
    specFiltered = p.imu.accelQuantum* ...
        round(specFiltered/p.imu.accelQuantum);
end
if p.imu.gyroQuantum > 0
    gyroFiltered = p.imu.gyroQuantum* ...
        round(gyroFiltered/p.imu.gyroQuantum);
end

specOut = specFiltered;
gyroOut = gyroFiltered;
components = struct('floorAccelWorld', floorAccelWorld);
end

function [output, filterState] = lowpass3(input, filterState, ...
    sampleTime, enabled, cutoffHz, order)
%LOWPASS3 Exact first-order low-pass cascade for three channels.
if ~enabled || cutoffHz <= 0 || order <= 0
    output = input;
    return
end
inputRow = input(:).';
if size(filterState, 1) ~= order
    filterState = repmat(inputRow, order, 1);
end
alpha = 1 - exp(-2*pi*cutoffHz*sampleTime);
stageInput = inputRow;
for stage = 1:order
    filterState(stage, :) = filterState(stage, :) + ...
        alpha*(stageInput - filterState(stage, :));
    stageInput = filterState(stage, :);
end
output = stageInput.';
end

function [specOut, gyroOut] = acquireOutput(fifoSpec, fifoGyro, imu)
%ACQUIREOUTPUT Latest-value polling or FIFO decimation.
mode = lower(char(imu.acquisitionMode));
if strcmp(mode, 'polling')
    specOut = fifoSpec(end, :).';
    gyroOut = fifoGyro(end, :).';
    return
end
if ~any(strcmp(mode, {'fifodecimate', 'fifo', 'decimate'}))
    error('ballbotImuMultirateStep:unknownAcquisitionMode', ...
        'unknown IMU acquisition mode %s', imu.acquisitionMode);
end
coefficients = imu.decimationCoefficients(:).';
if ~isempty(coefficients)
    tapCount = min(numel(coefficients), size(fifoSpec, 1));
    coefficients = coefficients(end - tapCount + 1:end);
    coefficients = coefficients/sum(coefficients);
    specOut = (coefficients*fifoSpec(end - tapCount + 1:end, :)).';
    gyroOut = (coefficients*fifoGyro(end - tapCount + 1:end, :)).';
else
    tapCount = imu.fifoDecimationTaps;
    if tapCount <= 0 || tapCount > size(fifoSpec, 1)
        tapCount = size(fifoSpec, 1);
    end
    specOut = mean(fifoSpec(end - tapCount + 1:end, :), 1).';
    gyroOut = mean(fifoGyro(end - tapCount + 1:end, :), 1).';
end
end
