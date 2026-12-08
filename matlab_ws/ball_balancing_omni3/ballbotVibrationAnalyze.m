function analysis = ballbotVibrationAnalyze(capture, options)
%BALLBOTVIBRATIONANALYZE Frequency-domain vibration analysis of a capture.
%   ANALYSIS = BALLBOTVIBRATIONANALYZE(CAPTURE) computes Welch PSDs,
%   spectrograms, octave-like band RMS values, the baseband energy created
%   by simple 200 Hz decimation, and wheel-speed-order tracking metrics for
%   the three acceleration and three gyroscope axes.  CAPTURE is the struct
%   returned by ballbotCaptureRead.
%
%   ANALYSIS = BALLBOTVIBRATIONANALYZE(CAPTURE, OPTIONS) accepts a struct
%   with any of these fields:
%     nfftWelch             Welch segment length (default 1024)
%     nfftSpectrogram       spectrogram segment length (default 512)
%     overlapFraction       segment overlap fraction (default 0.5)
%     frequencyBandsHz      Nx2 RMS bands (default [0.5 5; 5 30;
%                           30 100; 100 416])
%     decimatedRateHz       simple-decimation rate (default 200)
%     wheelHarmonics        wheel rotational harmonics (default [1 2 3 4])
%     frequencyToleranceHz  order-tracking half width (default twice the
%                           spectrogram frequency resolution)
%     minWheelFrequencyHz   minimum wheel rotational frequency used (0.2)
%     useLongestContiguous  analyze only the longest gap-free IMU sequence
%                           when sequence gaps exist (default true)
%
%   PSD units are (m/s^2)^2/Hz for acceleration and (rad/s)^2/Hz for gyro.
%   Band RMS values have the units of the underlying signal.  The analysis
%   uses the nominal IMU rate in the capture header as the uniform sample
%   rate; the reader's timestamp diagnostics quantify deviations and gaps.

if nargin < 2
    options = struct();
end
if ~isstruct(capture) || ~isfield(capture, 'imu') || ...
        ~isfield(capture, 'meta')
    error('ballbot:VibrationAnalyze:InvalidInput', ...
        'A capture struct from ballbotCaptureRead is required.');
end

defaults = struct( ...
    'nfftWelch', 1024, ...
    'nfftSpectrogram', 512, ...
    'overlapFraction', 0.5, ...
    'frequencyBandsHz', [0.5, 5; 5, 30; 30, 100; 100, 416], ...
    'decimatedRateHz', 200, ...
    'wheelHarmonics', [1, 2, 3, 4], ...
    'frequencyToleranceHz', [], ...
    'minWheelFrequencyHz', 0.2, ...
    'useLongestContiguous', true);
options = mergeOptions(defaults, options, 'ballbot:VibrationAnalyze:InvalidOption');
validateNumericOption(options.nfftWelch, 'nfftWelch', 8);
validateNumericOption(options.nfftSpectrogram, 'nfftSpectrogram', 8);
if ~(isscalar(options.overlapFraction) && ...
        options.overlapFraction >= 0 && options.overlapFraction < 1)
    error('ballbot:VibrationAnalyze:InvalidOption', ...
        'overlapFraction must be in [0, 1).');
end
if ~(ismatrix(options.frequencyBandsHz) && ...
        size(options.frequencyBandsHz, 2) == 2 && ...
        all(options.frequencyBandsHz(:, 2) > options.frequencyBandsHz(:, 1)) && ...
        all(options.frequencyBandsHz(:) >= 0))
    error('ballbot:VibrationAnalyze:InvalidOption', ...
        'frequencyBandsHz must be an Nx2 matrix of ascending nonnegative bands.');
end

fs = capture.meta.imuOdrHz;
sampleCountAll = numel(capture.imu.time);
if options.useLongestContiguous
    rangeStart = capture.diagnostics.imu.longestContiguousStartRow;
    rangeEnd = capture.diagnostics.imu.longestContiguousEndRow;
else
    rangeStart = 1;
    rangeEnd = sampleCountAll;
end
sampleIndex = rangeStart:rangeEnd;
time = capture.imu.time(sampleIndex);
accel = capture.imu.accel(sampleIndex, :);
gyro = capture.imu.gyro(sampleIndex, :);
sampleCount = numel(time);
if sampleCount < 8
    error('ballbot:VibrationAnalyze:InsufficientData', ...
        'At least 8 IMU samples are required for vibration analysis.');
end

nfftWelch = min(round(options.nfftWelch), sampleCount);
[frequency, accelPsd] = welchMatrix(accel, fs, nfftWelch, ...
    options.overlapFraction);
[~, gyroPsd] = welchMatrix(gyro, fs, nfftWelch, ...
    options.overlapFraction);

nfftSpectrogram = min(round(options.nfftSpectrogram), sampleCount);
[spectrogramTime, spectrogramFrequency, accelSpectrogram] = ...
    spectrogramMatrix(time, accel, fs, nfftSpectrogram, ...
    options.overlapFraction);
[~, ~, gyroSpectrogram] = spectrogramMatrix(time, gyro, fs, ...
    nfftSpectrogram, options.overlapFraction);

bandCount = size(options.frequencyBandsHz, 1);
accelBandPower = zeros(bandCount, 3);
gyroBandPower = zeros(bandCount, 3);
for bandIndex = 1:bandCount
    lowHz = options.frequencyBandsHz(bandIndex, 1);
    highHz = options.frequencyBandsHz(bandIndex, 2);
    for axisIndex = 1:3
        accelBandPower(bandIndex, axisIndex) = bandPower( ...
            frequency, accelPsd(:, axisIndex), lowHz, highHz);
        gyroBandPower(bandIndex, axisIndex) = bandPower( ...
            frequency, gyroPsd(:, axisIndex), lowHz, highHz);
    end
end
accelBandRms = sqrt(max(accelBandPower, 0));
gyroBandRms = sqrt(max(gyroBandPower, 0));

aliasAccel = estimateAliasing(frequency, accelPsd, fs, ...
    options.decimatedRateHz);
aliasGyro = estimateAliasing(frequency, gyroPsd, fs, ...
    options.decimatedRateHz);

if isempty(options.frequencyToleranceHz)
    frequencyToleranceHz = max(2*(spectrogramFrequency(2) - ...
        spectrogramFrequency(1)), 1.0);
else
    frequencyToleranceHz = options.frequencyToleranceHz;
end
wheelTracking = trackWheelOrders(spectrogramTime, spectrogramFrequency, ...
    accelSpectrogram, capture.ctx, options.wheelHarmonics, ...
    frequencyToleranceHz, options.minWheelFrequencyHz);

[accelPeakFrequency, accelPeakPsd] = spectralPeaks(frequency, accelPsd);
[gyroPeakFrequency, gyroPeakPsd] = spectralPeaks(frequency, gyroPsd);

analysis = struct();
analysis.sampleRateHz = fs;
analysis.nyquistHz = fs/2;
analysis.sampleCount = sampleCount;
analysis.sampleCountTotal = sampleCountAll;
analysis.rangeStartRow = rangeStart;
analysis.rangeEndRow = rangeEnd;
analysis.timeStart = time(1);
analysis.timeEnd = time(end);
analysis.duration = time(end) - time(1);
analysis.frequency = frequency;
analysis.accelPsd = accelPsd;
analysis.gyroPsd = gyroPsd;
analysis.accelPeakFrequency = accelPeakFrequency;
analysis.accelPeakPsd = accelPeakPsd;
analysis.gyroPeakFrequency = gyroPeakFrequency;
analysis.gyroPeakPsd = gyroPeakPsd;
analysis.frequencyBandsHz = options.frequencyBandsHz;
analysis.accelBandPower = accelBandPower;
analysis.accelBandRms = accelBandRms;
analysis.gyroBandPower = gyroBandPower;
analysis.gyroBandRms = gyroBandRms;
analysis.spectrogram = struct( ...
    'time', spectrogramTime, ...
    'frequency', spectrogramFrequency, ...
    'accelPower', accelSpectrogram, ...
    'gyroPower', gyroSpectrogram);
analysis.alias = struct( ...
    'accel', aliasAccel, ...
    'gyro', aliasGyro, ...
    'decimatedRateHz', options.decimatedRateHz, ...
    'nyquistHz', options.decimatedRateHz/2);
analysis.wheelTracking = wheelTracking;
analysis.options = options;
analysis.units = struct( ...
    'accelPsd', '(m/s^2)^2/Hz', ...
    'gyroPsd', '(rad/s)^2/Hz', ...
    'accelBandRms', 'm/s^2', ...
    'gyroBandRms', 'rad/s');
analysis.dataQuality = struct( ...
    'imuMissingCount', capture.diagnostics.imu.missingCount, ...
    'ctxMissingCount', capture.diagnostics.ctx.missingCount, ...
    'footerImuCountDelta', capture.diagnostics.footerImuCountDelta, ...
    'fifoOverflow', capture.footer.fifoOverflow, ...
    'fifoDropped', capture.footer.fifoDropped, ...
    'excludedSampleCount', sampleCountAll - sampleCount);
end

function options = mergeOptions(defaults, options, errorId)
if isempty(options)
    options = defaults;
    return;
end
if ~isstruct(options)
    error(errorId, 'Options must be a struct.');
end
defaultNames = fieldnames(defaults);
suppliedNames = fieldnames(options);
unknown = setdiff(suppliedNames, defaultNames);
if ~isempty(unknown)
    error(errorId, 'Unknown option: %s', unknown{1});
end
merged = defaults;
for index = 1:numel(suppliedNames)
    merged.(suppliedNames{index}) = options.(suppliedNames{index});
end
options = merged;
end

function validateNumericOption(value, name, minimum)
if ~(isscalar(value) && isfinite(value) && value >= minimum)
    error('ballbot:VibrationAnalyze:InvalidOption', ...
        '%s must be a finite scalar >= %g.', name, minimum);
end
end

function [frequency, psd] = welchMatrix(values, fs, nfft, overlapFraction)
[sampleCount, channelCount] = size(values);
nfft = min(max(2, round(nfft)), sampleCount);
hop = max(1, round(nfft*(1 - overlapFraction)));
starts = frameStarts(sampleCount, nfft, hop);
window = hannWindow(nfft);
windowPower = sum(window.^2);
oneSidedCount = floor(nfft/2) + 1;
frequency = (0:oneSidedCount - 1).'*fs/nfft;
psd = zeros(oneSidedCount, channelCount);
if mod(nfft, 2) == 0
    doubledBins = 2:(oneSidedCount - 1);
else
    doubledBins = 2:oneSidedCount;
end
for channel = 1:channelCount
    accumulated = zeros(oneSidedCount, 1);
    for frame = 1:numel(starts)
        rows = starts(frame):starts(frame) + nfft - 1;
        segment = values(rows, channel);
        segment = segment - mean(segment);
        spectrum = fft(segment.*window, nfft);
        oneSided = abs(spectrum(1:oneSidedCount)).^2/(fs*windowPower);
        oneSided(doubledBins) = 2*oneSided(doubledBins);
        accumulated = accumulated + oneSided;
    end
    psd(:, channel) = accumulated/numel(starts);
end
end

function [frameTime, frequency, power] = spectrogramMatrix( ...
    time, values, fs, nfft, overlapFraction)
[sampleCount, channelCount] = size(values);
nfft = min(max(2, round(nfft)), sampleCount);
hop = max(1, round(nfft*(1 - overlapFraction)));
starts = frameStarts(sampleCount, nfft, hop);
window = hannWindow(nfft);
windowPower = sum(window.^2);
oneSidedCount = floor(nfft/2) + 1;
frequency = (0:oneSidedCount - 1).'*fs/nfft;
frameCount = numel(starts);
frameTime = zeros(frameCount, 1);
power = zeros(oneSidedCount, frameCount, channelCount);
if mod(nfft, 2) == 0
    doubledBins = 2:(oneSidedCount - 1);
else
    doubledBins = 2:oneSidedCount;
end
for frame = 1:frameCount
    rows = starts(frame):starts(frame) + nfft - 1;
    frameTime(frame) = 0.5*(time(rows(1)) + time(rows(end)));
    for channel = 1:channelCount
        segment = values(rows, channel);
        segment = segment - mean(segment);
        spectrum = fft(segment.*window, nfft);
        oneSided = abs(spectrum(1:oneSidedCount)).^2/(fs*windowPower);
        oneSided(doubledBins) = 2*oneSided(doubledBins);
        power(:, frame, channel) = oneSided;
    end
end
end

function starts = frameStarts(sampleCount, nfft, hop)
lastStart = sampleCount - nfft + 1;
starts = 1:hop:lastStart;
if isempty(starts)
    starts = 1;
elseif starts(end) ~= lastStart
    starts(end + 1) = lastStart;
end
starts = starts(:);
end

function window = hannWindow(lengthValue)
if lengthValue == 1
    window = 1;
else
    n = (0:lengthValue - 1).';
    window = 0.5 - 0.5*cos(2*pi*n/(lengthValue - 1));
end
end

function power = bandPower(frequency, psd, lowHz, highHz)
highHz = min(highHz, frequency(end));
lowHz = max(lowHz, frequency(1));
if ~(highHz > lowHz)
    power = 0;
    return;
end
inside = frequency > lowHz & frequency < highHz;
grid = [lowHz; frequency(inside); highHz];
values = interp1(frequency, psd, grid, 'linear', 0);
power = trapz(grid, values);
end

function alias = estimateAliasing(frequency, psd, highRateHz, lowRateHz)
nyquistLow = lowRateHz/2;
channelCount = size(psd, 2);
dfIn = median(diff(frequency));
outputBinCount = max(2, floor(nyquistLow/dfIn) + 1);
outputFrequency = linspace(0, nyquistLow, outputBinCount).';
dfOut = outputFrequency(2) - outputFrequency(1);
directPsd = zeros(outputBinCount, channelCount);
aliasedPsd = zeros(outputBinCount, channelCount);
folded = foldFrequency(frequency, lowRateHz);
for channel = 1:channelCount
    binPower = psd(:, channel)*dfIn;
    outputIndex = round(folded/dfOut) + 1;
    outputIndex = min(max(outputIndex, 1), outputBinCount);
    directSource = frequency <= nyquistLow;
    for sourceIndex = 1:numel(frequency)
        targetIndex = outputIndex(sourceIndex);
        if directSource(sourceIndex)
            directPsd(targetIndex, channel) = ...
                directPsd(targetIndex, channel) + binPower(sourceIndex);
        else
            aliasedPsd(targetIndex, channel) = ...
                aliasedPsd(targetIndex, channel) + binPower(sourceIndex);
        end
    end
end
directPsd = directPsd/dfOut;
aliasedPsd = aliasedPsd/dfOut;
basebandPsd = directPsd + aliasedPsd;
directPower = zeros(1, channelCount);
aliasedPower = zeros(1, channelCount);
peakFrequency = nan(1, channelCount);
peakPsd = zeros(1, channelCount);
for channel = 1:channelCount
    directPower(channel) = bandPower(frequency, psd(:, channel), ...
        0, nyquistLow);
    aliasedPower(channel) = bandPower(frequency, psd(:, channel), ...
        nyquistLow, highRateHz/2);
    [peakPsd(channel), peakIndex] = max(aliasedPsd(:, channel));
    if peakPsd(channel) > 0
        peakFrequency(channel) = outputFrequency(peakIndex);
    end
end
totalPower = directPower + aliasedPower;
fractionAliased = zeros(size(totalPower));
nonzero = totalPower > 0;
fractionAliased(nonzero) = aliasedPower(nonzero)./totalPower(nonzero);
alias = struct( ...
    'frequency', outputFrequency, ...
    'directPsd', directPsd, ...
    'aliasedPsd', aliasedPsd, ...
    'basebandPsd', basebandPsd, ...
    'directPower', directPower, ...
    'aliasedPower', aliasedPower, ...
    'aliasedRms', sqrt(max(aliasedPower, 0)), ...
    'basebandPower', totalPower, ...
    'fractionAliased', fractionAliased, ...
    'peakFrequency', peakFrequency, ...
    'peakPsd', peakPsd);
end

function folded = foldFrequency(frequency, sampleRateHz)
nyquist = sampleRateHz/2;
wrapped = mod(frequency, sampleRateHz);
folded = wrapped;
upper = wrapped > nyquist;
folded(upper) = sampleRateHz - wrapped(upper);
end

function [peakFrequency, peakPsd] = spectralPeaks(frequency, psd)
peakFrequency = nan(1, size(psd, 2));
peakPsd = zeros(1, size(psd, 2));
for channel = 1:size(psd, 2)
    [peakPsd(channel), peakIndex] = max(psd(:, channel));
    if peakPsd(channel) > 0
        peakFrequency(channel) = frequency(peakIndex);
    end
end
end

function tracking = trackWheelOrders(frameTime, frequency, accelPower, ...
    ctx, harmonics, toleranceHz, minWheelFrequencyHz)
harmonics = harmonics(:).';
harmonics = harmonics(isfinite(harmonics) & harmonics >= 1);
if isempty(harmonics)
    harmonics = 1;
end
if numel(ctx.time) >= 2
    wheelRate = interp1(ctx.time, ctx.wheelRate, frameTime, 'linear', NaN);
else
    wheelRate = nan(numel(frameTime), 3);
end
wheelFrequency = abs(wheelRate)/(2*pi);
entryCount = 3*3*numel(harmonics);
entries = zeros(entryCount, 10);
entryRow = 0;
frequencyStep = frequency(2) - frequency(1);
for wheelIndex = 1:3
    for axisIndex = 1:3
        for harmonicIndex = 1:numel(harmonics)
            harmonic = harmonics(harmonicIndex);
            predicted = harmonic*wheelFrequency(:, wheelIndex);
            valid = isfinite(predicted) & ...
                wheelFrequency(:, wheelIndex) >= minWheelFrequencyHz & ...
                predicted >= frequency(1) & ...
                predicted <= frequency(end);
            validFrames = find(valid);
            predictedObserved = zeros(0, 1);
            measuredObserved = zeros(0, 1);
            deviationObserved = zeros(0, 1);
            prominenceObserved = zeros(0, 1);
            powerObserved = zeros(0, 1);
            for frameIndex = validFrames.'
                target = predicted(frameIndex);
                searchMask = frequency >= target - toleranceHz & ...
                    frequency <= target + toleranceHz;
                if nnz(searchMask) < 2
                    continue;
                end
                spectrum = accelPower(:, frameIndex, axisIndex);
                searchFrequency = frequency(searchMask);
                searchPower = spectrum(searchMask);
                [peakPower, peakIndex] = max(searchPower);
                measuredFrequency = searchFrequency(peakIndex);
                outerMask = frequency >= target - 4*toleranceHz & ...
                    frequency <= target + 4*toleranceHz;
                innerMask = frequency >= target - 1.25*toleranceHz & ...
                    frequency <= target + 1.25*toleranceHz;
                baselineMask = outerMask & ~innerMask;
                if nnz(baselineMask) >= 2
                    baseline = median(spectrum(baselineMask));
                else
                    baseline = median(spectrum);
                end
                prominenceDb = 10*log10((peakPower + eps)/(baseline + eps));
                predictedObserved(end + 1, 1) = target; %#ok<AGROW>
                measuredObserved(end + 1, 1) = measuredFrequency; %#ok<AGROW>
                deviationObserved(end + 1, 1) = ...
                    measuredFrequency - target; %#ok<AGROW>
                prominenceObserved(end + 1, 1) = prominenceDb; %#ok<AGROW>
                powerObserved(end + 1, 1) = peakPower; %#ok<AGROW>
            end
            validFrameCount = numel(predictedObserved);
            if validFrameCount >= 3 && std(predictedObserved) > 0 && ...
                    std(measuredObserved) > 0
                correlationMatrix = corrcoef(predictedObserved, measuredObserved);
                frequencyCorrelation = correlationMatrix(1, 2);
            else
                frequencyCorrelation = NaN;
            end
            if validFrameCount > 0
                trackedFraction = nnz(prominenceObserved >= 3)/validFrameCount;
                medianDeviationHz = median(deviationObserved);
                medianProminenceDb = median(prominenceObserved);
                meanPeakPower = mean(powerObserved);
            else
                trackedFraction = 0;
                medianDeviationHz = NaN;
                medianProminenceDb = NaN;
                meanPeakPower = 0;
            end
            entryRow = entryRow + 1;
            entries(entryRow, :) = [wheelIndex, axisIndex, harmonic, ...
                nnz(valid), validFrameCount, trackedFraction, ...
                frequencyCorrelation, medianDeviationHz, ...
                medianProminenceDb, meanPeakPower];
        end
    end
end
wheel = entries(:, 1);
axisIndexColumn = entries(:, 2);
harmonicColumn = entries(:, 3);
eligibleFrameCount = entries(:, 4);
validFrameCount = entries(:, 5);
trackedFraction = entries(:, 6);
frequencyCorrelation = entries(:, 7);
medianDeviationHz = entries(:, 8);
medianProminenceDb = entries(:, 9);
meanPeakPower = entries(:, 10);
entryTable = table(wheel, axisIndexColumn, harmonicColumn, ...
    eligibleFrameCount, validFrameCount, trackedFraction, ...
    frequencyCorrelation, medianDeviationHz, medianProminenceDb, ...
    meanPeakPower, 'VariableNames', {'wheel', 'axis', 'harmonic', ...
    'eligibleFrameCount', 'validFrameCount', 'trackedFraction', ...
    'frequencyCorrelation', 'medianDeviationHz', ...
    'medianProminenceDb', 'meanPeakPower'});
tracking = struct( ...
    'entries', entries, ...
    'table', entryTable, ...
    'time', frameTime, ...
    'wheelFrequency', wheelFrequency, ...
    'wheelRate', wheelRate, ...
    'harmonics', harmonics, ...
    'frequencyToleranceHz', toleranceHz, ...
    'frequencyResolutionHz', frequencyStep, ...
    'prominenceThresholdDb', 3);
end
