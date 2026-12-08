function report = ballbotCaptureReport(captureFile, outputDir, options)
%BALLBOTCAPTUREREPORT Generate figures and numeric tables for a capture.
%   REPORT = BALLBOTCAPTUREREPORT(CAPTUREFILE) reads an issue-15 bbimu
%   text capture, runs vibration analysis, non-causal reference-attitude
%   estimation and offline estimator replay, then writes a self-contained
%   report directory containing PNG figures, CSV numeric tables and a
%   Japanese report.md index.
%
%   REPORT = BALLBOTCAPTUREREPORT(CAPTUREFILE, OUTPUTDIR, OPTIONS)
%   selects the output directory and behavior.  OPTIONS fields:
%     analysisOptions   struct forwarded to ballbotVibrationAnalyze
%     referenceOptions  struct forwarded to ballbotReferenceAttitude
%     replayOptions     struct forwarded to ballbotEstimatorReplay
%     writeFigures      write PNG figures (default true)
%     writeMat          save analysis_results.mat with full results
%                       (default false)
%
%   The returned REPORT contains the computed analysis, reference, replay,
%   paths and scalar summary values so callers can inspect results without
%   parsing the generated files.

if nargin < 2
    outputDir = [];
end
if nargin < 3
    options = struct();
end
defaults = struct( ...
    'analysisOptions', struct(), ...
    'referenceOptions', struct(), ...
    'replayOptions', struct(), ...
    'writeFigures', true, ...
    'writeMat', false);
options = mergeOptions(defaults, options);

captureFile = char(captureFile);
if isempty(outputDir)
    [parentDir, baseName, ~] = fileparts(captureFile);
    if isempty(parentDir)
        parentDir = pwd;
    end
    outputDir = fullfile(parentDir, [baseName '_report']);
end
if exist(outputDir, 'dir') ~= 7
    mkdir(outputDir);
end

capture = ballbotCaptureRead(captureFile);
alignment = ballbotCaptureAlign(capture);
analysis = ballbotVibrationAnalyze(capture, options.analysisOptions);
reference = ballbotReferenceAttitude(capture, options.referenceOptions);
replay = ballbotEstimatorReplay(capture, reference, options.replayOptions);

paths = struct();
paths.outputDir = outputDir;
paths.summaryCsv = fullfile(outputDir, 'summary.csv');
paths.bandRmsCsv = fullfile(outputDir, 'band_rms.csv');
paths.aliasingCsv = fullfile(outputDir, 'aliasing.csv');
paths.wheelTrackingCsv = fullfile(outputDir, 'wheel_tracking.csv');
paths.replayErrorCsv = fullfile(outputDir, 'replay_error.csv');
paths.sequenceGapsCsv = fullfile(outputDir, 'sequence_gaps.csv');
paths.reportMarkdown = fullfile(outputDir, 'report.md');

summaryTable = makeSummaryTable(capture, alignment, analysis, replay);
bandTable = makeBandRmsTable(analysis);
aliasTable = makeAliasingTable(analysis);
replayTable = makeReplayErrorTable(replay);
gapTable = makeSequenceGapTable(capture);
writetable(summaryTable, paths.summaryCsv);
writetable(bandTable, paths.bandRmsCsv);
writetable(aliasTable, paths.aliasingCsv);
writetable(analysis.wheelTracking.table, paths.wheelTrackingCsv);
writetable(replayTable, paths.replayErrorCsv);
writetable(gapTable, paths.sequenceGapsCsv);

figureNames = struct( ...
    'timeseries', '01_timeseries.png', ...
    'psd', '02_psd.png', ...
    'spectrogram', '03_acceleration_spectrogram.png', ...
    'aliasing', '04_aliasing.png', ...
    'wheelTracking', '05_wheel_tracking.png', ...
    'attitudeReplay', '06_attitude_replay.png');
paths.figures = struct();
if options.writeFigures
    paths.figures.timeseries = fullfile(outputDir, figureNames.timeseries);
    paths.figures.psd = fullfile(outputDir, figureNames.psd);
    paths.figures.spectrogram = fullfile(outputDir, figureNames.spectrogram);
    paths.figures.aliasing = fullfile(outputDir, figureNames.aliasing);
    paths.figures.wheelTracking = fullfile(outputDir, figureNames.wheelTracking);
    paths.figures.attitudeReplay = fullfile(outputDir, figureNames.attitudeReplay);
    writeTimeSeriesFigure(capture, paths.figures.timeseries);
    writePsdFigure(analysis, paths.figures.psd);
    writeSpectrogramFigure(analysis, paths.figures.spectrogram);
    writeAliasingFigure(analysis, paths.figures.aliasing);
    writeWheelTrackingFigure(analysis, paths.figures.wheelTracking);
    writeAttitudeReplayFigure(reference, replay, paths.figures.attitudeReplay);
end

writeMarkdownReport(paths.reportMarkdown, figureNames, capture, ...
    analysis, replay, options.writeFigures);

if options.writeMat
    paths.analysisMat = fullfile(outputDir, 'analysis_results.mat');
    save(paths.analysisMat, 'capture', 'alignment', 'analysis', ...
        'reference', 'replay', '-v7.3');
end

report = struct();
report.paths = paths;
report.captureFile = captureFile;
report.captureDiagnostics = capture.diagnostics;
report.analysis = analysis;
report.reference = reference;
report.replay = replay;
report.summary = struct( ...
    'duration', capture.diagnostics.duration, ...
    'imuRows', numel(capture.imu.seq), ...
    'ctxRows', numel(capture.ctx.seq), ...
    'imuMissingCount', capture.diagnostics.imu.missingCount, ...
    'ctxMissingCount', capture.diagnostics.ctx.missingCount, ...
    'tiltErrorRmsDeg', replay.errorSummary.tiltErrorRmsDeg, ...
    'tiltErrorMaxDeg', replay.errorSummary.tiltErrorMaxDeg, ...
    'onboardTiltErrorRmsDeg', replay.onboardErrorSummary.tiltErrorRmsDeg, ...
    'onboardTiltErrorMaxDeg', replay.onboardErrorSummary.tiltErrorMaxDeg);
end

function options = mergeOptions(defaults, options)
if isempty(options)
    options = defaults;
    return;
end
if ~isstruct(options)
    error('ballbot:CaptureReport:InvalidOption', ...
        'Options must be a struct.');
end
defaultNames = fieldnames(defaults);
suppliedNames = fieldnames(options);
unknown = setdiff(suppliedNames, defaultNames);
if ~isempty(unknown)
    error('ballbot:CaptureReport:InvalidOption', ...
        'Unknown option: %s', unknown{1});
end
merged = defaults;
for index = 1:numel(suppliedNames)
    merged.(suppliedNames{index}) = options.(suppliedNames{index});
end
options = merged;
end

function summaryTable = makeSummaryTable(capture, alignment, analysis, replay)
names = {
    'imu_rows'
    'ctx_rows'
    'duration_s'
    'nominal_imu_rate_hz'
    'measured_imu_rate_hz'
    'nominal_context_rate_hz'
    'measured_context_rate_hz'
    'imu_missing_samples'
    'ctx_missing_samples'
    'footer_imu_count_delta'
    'fifo_overflow'
    'fifo_dropped'
    'control_overrun'
    'i2c_error'
    'valid_ctx_reference_fraction'
    'analysis_time_start_s'
    'analysis_time_end_s'
    'replay_samples'
    'replay_tilt_error_rms_deg'
    'replay_tilt_error_max_deg'
    'captured_attitude_error_rms_deg'
    'captured_attitude_error_max_deg'
    };
values = [
    numel(capture.imu.seq)
    numel(capture.ctx.seq)
    capture.diagnostics.duration
    capture.meta.imuOdrHz
    capture.diagnostics.measuredImuRateHz
    capture.meta.contextRateHz
    capture.diagnostics.measuredContextRateHz
    capture.diagnostics.imu.missingCount
    capture.diagnostics.ctx.missingCount
    capture.diagnostics.footerImuCountDelta
    capture.footer.fifoOverflow
    capture.footer.fifoDropped
    capture.footer.controlOverrun
    capture.footer.i2cError
    alignment.diagnostics.validCtxReferenceFraction
    analysis.timeStart
    analysis.timeEnd
    replay.diagnostics.sampleCount
    replay.errorSummary.tiltErrorRmsDeg
    replay.errorSummary.tiltErrorMaxDeg
    replay.onboardErrorSummary.tiltErrorRmsDeg
    replay.onboardErrorSummary.tiltErrorMaxDeg
    ];
summaryTable = table(string(names), values, ...
    'VariableNames', {'name', 'value'});
end

function bandTable = makeBandRmsTable(analysis)
bandCount = size(analysis.frequencyBandsHz, 1);
rowCount = 2*bandCount;
signal = strings(rowCount, 1);
bandLowHz = zeros(rowCount, 1);
bandHighHz = zeros(rowCount, 1);
xRms = zeros(rowCount, 1);
yRms = zeros(rowCount, 1);
zRms = zeros(rowCount, 1);
unit = strings(rowCount, 1);
row = 0;
for bandIndex = 1:bandCount
    row = row + 1;
    signal(row) = "accel";
    bandLowHz(row) = analysis.frequencyBandsHz(bandIndex, 1);
    bandHighHz(row) = analysis.frequencyBandsHz(bandIndex, 2);
    xRms(row) = analysis.accelBandRms(bandIndex, 1);
    yRms(row) = analysis.accelBandRms(bandIndex, 2);
    zRms(row) = analysis.accelBandRms(bandIndex, 3);
    unit(row) = "m/s^2";
end
for bandIndex = 1:bandCount
    row = row + 1;
    signal(row) = "gyro";
    bandLowHz(row) = analysis.frequencyBandsHz(bandIndex, 1);
    bandHighHz(row) = analysis.frequencyBandsHz(bandIndex, 2);
    xRms(row) = analysis.gyroBandRms(bandIndex, 1);
    yRms(row) = analysis.gyroBandRms(bandIndex, 2);
    zRms(row) = analysis.gyroBandRms(bandIndex, 3);
    unit(row) = "rad/s";
end
bandTable = table(signal, bandLowHz, bandHighHz, xRms, yRms, zRms, unit);
end

function aliasTable = makeAliasingTable(analysis)
signalNames = {'accel', 'gyro'};
axisNames = {'x', 'y', 'z'};
rowCount = 2*3;
signal = strings(rowCount, 1);
axisName = strings(rowCount, 1);
directPower = zeros(rowCount, 1);
aliasedPower = zeros(rowCount, 1);
aliasedRms = zeros(rowCount, 1);
basebandPower = zeros(rowCount, 1);
fractionAliased = zeros(rowCount, 1);
peakFrequencyHz = zeros(rowCount, 1);
row = 0;
for signalIndex = 1:2
    alias = analysis.alias.(signalNames{signalIndex});
    for axisIndex = 1:3
        row = row + 1;
        signal(row) = string(signalNames{signalIndex});
        axisName(row) = string(axisNames{axisIndex});
        directPower(row) = alias.directPower(axisIndex);
        aliasedPower(row) = alias.aliasedPower(axisIndex);
        aliasedRms(row) = alias.aliasedRms(axisIndex);
        basebandPower(row) = alias.basebandPower(axisIndex);
        fractionAliased(row) = alias.fractionAliased(axisIndex);
        peakFrequencyHz(row) = alias.peakFrequency(axisIndex);
    end
end
unit = strings(rowCount, 1);
unit(signal == "accel") = "m/s^2";
unit(signal == "gyro") = "rad/s";
aliasTable = table(signal, axisName, directPower, aliasedPower, ...
    aliasedRms, basebandPower, fractionAliased, peakFrequencyHz, unit);
end

function replayTable = makeReplayErrorTable(replay)
series = ["offline_replay"; "captured_context_attitude"];
rmsRad = [replay.errorSummary.tiltErrorRmsRad; ...
    replay.onboardErrorSummary.tiltErrorRmsRad];
maxRad = [replay.errorSummary.tiltErrorMaxRad; ...
    replay.onboardErrorSummary.tiltErrorMaxRad];
rmsDeg = [replay.errorSummary.tiltErrorRmsDeg; ...
    replay.onboardErrorSummary.tiltErrorRmsDeg];
maxDeg = [replay.errorSummary.tiltErrorMaxDeg; ...
    replay.onboardErrorSummary.tiltErrorMaxDeg];
replayTable = table(series, rmsRad, maxRad, rmsDeg, maxDeg);
end

function gapTable = makeSequenceGapTable(capture)
totalGaps = capture.diagnostics.imu.gapCount + capture.diagnostics.ctx.gapCount;
stream = strings(totalGaps, 1);
gapAfterRow = zeros(totalGaps, 1);
seqBefore = zeros(totalGaps, 1);
seqAfter = zeros(totalGaps, 1);
missingCount = zeros(totalGaps, 1);
timeGapSeconds = zeros(totalGaps, 1);
row = 0;
for gapIndex = 1:capture.diagnostics.imu.gapCount
    row = row + 1;
    source = capture.diagnostics.imu;
    stream(row) = "imu";
    gapAfterRow(row) = source.gapAfterRow(gapIndex);
    seqBefore(row) = source.gapBeforeSeq(gapIndex);
    seqAfter(row) = source.gapAfterSeq(gapIndex);
    missingCount(row) = seqAfter(row) - seqBefore(row) - 1;
    timeGapSeconds(row) = capture.imu.time(source.gapAfterRow(gapIndex) + 1) - ...
        capture.imu.time(source.gapAfterRow(gapIndex));
end
for gapIndex = 1:capture.diagnostics.ctx.gapCount
    row = row + 1;
    source = capture.diagnostics.ctx;
    stream(row) = "ctx";
    gapAfterRow(row) = source.gapAfterRow(gapIndex);
    seqBefore(row) = source.gapBeforeSeq(gapIndex);
    seqAfter(row) = source.gapAfterSeq(gapIndex);
    missingCount(row) = seqAfter(row) - seqBefore(row) - 1;
    timeGapSeconds(row) = capture.ctx.time(source.gapAfterRow(gapIndex) + 1) - ...
        capture.ctx.time(source.gapAfterRow(gapIndex));
end
gapTable = table(stream, gapAfterRow, seqBefore, seqAfter, ...
    missingCount, timeGapSeconds);
end

function writeTimeSeriesFigure(capture, filePath)
fig = newReportFigure([1200, 850]);
tiledlayout(fig, 3, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile;
plotDownsampled(capture.imu.time, capture.imu.accel);
grid on;
ylabel('m/s^2');
title('IMU acceleration');
legend({'x', 'y', 'z'}, 'Location', 'eastoutside');
nexttile;
plotDownsampled(capture.imu.time, capture.imu.gyro);
grid on;
ylabel('rad/s');
title('IMU gyro');
legend({'x', 'y', 'z'}, 'Location', 'eastoutside');
nexttile;
plotDownsampled(capture.ctx.time, capture.ctx.wheelRate);
grid on;
ylabel('rad/s');
xlabel('capture time (s)');
title('Context wheel rate');
legend({'wheel 1', 'wheel 2', 'wheel 3'}, 'Location', 'eastoutside');
print(fig, filePath, '-dpng', '-r120');
close(fig);
end

function writePsdFigure(analysis, filePath)
fig = newReportFigure([1200, 800]);
tiledlayout(fig, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile;
semilogx(analysis.frequency, analysis.accelPsd, 'LineWidth', 1.0);
grid on;
xlim([0.1, analysis.nyquistHz]);
ylabel('(m/s^2)^2/Hz');
title('Welch PSD - acceleration');
legend({'x', 'y', 'z'}, 'Location', 'northeast');
nexttile;
semilogx(analysis.frequency, analysis.gyroPsd, 'LineWidth', 1.0);
grid on;
xlim([0.1, analysis.nyquistHz]);
xlabel('frequency (Hz)');
ylabel('(rad/s)^2/Hz');
title('Welch PSD - gyro');
legend({'x', 'y', 'z'}, 'Location', 'northeast');
print(fig, filePath, '-dpng', '-r120');
close(fig);
end

function writeSpectrogramFigure(analysis, filePath)
fig = newReportFigure([1200, 900]);
tiledlayout(fig, 3, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
labels = {'x', 'y', 'z'};
for axisIndex = 1:3
    nexttile;
    power = analysis.spectrogram.accelPower(:, :, axisIndex);
    plotPowerSpectrogram(analysis.spectrogram.time, ...
        analysis.spectrogram.frequency, power, analysis.nyquistHz);
    title(['Acceleration spectrogram ' labels{axisIndex}]);
end
xlabel('capture time (s)');
print(fig, filePath, '-dpng', '-r120');
close(fig);
end

function writeAliasingFigure(analysis, filePath)
fig = newReportFigure([1200, 850]);
tiledlayout(fig, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile;
semilogy(analysis.alias.accel.frequency, analysis.alias.accel.aliasedPsd, ...
    'LineWidth', 1.1);
grid on;
ylabel('aliased PSD');
title('Acceleration energy aliased into 0-100 Hz by simple 200 Hz decimation');
legend({'x', 'y', 'z'}, 'Location', 'northeast');
nexttile;
semilogy(analysis.alias.gyro.frequency, analysis.alias.gyro.aliasedPsd, ...
    'LineWidth', 1.1);
grid on;
xlabel('folded frequency (Hz)');
ylabel('aliased PSD');
title('Gyro energy aliased into 0-100 Hz by simple 200 Hz decimation');
legend({'x', 'y', 'z'}, 'Location', 'northeast');
print(fig, filePath, '-dpng', '-r120');
close(fig);
end

function writeWheelTrackingFigure(analysis, filePath)
fig = newReportFigure([1200, 760]);
totalRms = sum(analysis.accelBandRms, 1);
[~, axisIndex] = max(totalRms);
power = analysis.spectrogram.accelPower(:, :, axisIndex);
plotPowerSpectrogram(analysis.spectrogram.time, ...
    analysis.spectrogram.frequency, power, min(analysis.nyquistHz, 160));
hold on;
colors = lines(3);
for wheelIndex = 1:3
    plot(analysis.wheelTracking.time, ...
        analysis.wheelTracking.wheelFrequency(:, wheelIndex), ...
        'Color', colors(wheelIndex, :), 'LineWidth', 1.4);
end
for wheelIndex = 1:3
    plot(analysis.wheelTracking.time, ...
        2*analysis.wheelTracking.wheelFrequency(:, wheelIndex), '--', ...
        'Color', colors(wheelIndex, :), 'LineWidth', 0.8);
end
hold off;
title(['Acceleration spectrogram with wheel rotational frequency overlay (axis ' ...
    char('x' + axisIndex - 1) ')']);
legend({'wheel 1 x1', 'wheel 2 x1', 'wheel 3 x1', ...
    'wheel 1 x2', 'wheel 2 x2', 'wheel 3 x2'}, 'Location', 'northeast');
xlabel('capture time (s)');
print(fig, filePath, '-dpng', '-r120');
close(fig);
end

function writeAttitudeReplayFigure(reference, replay, filePath)
fig = newReportFigure([1200, 850]);
tiledlayout(fig, 3, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile;
plot(reference.time, rad2deg(reference.euler(:, 1)), 'LineWidth', 1.1);
hold on;
plot(replay.time, rad2deg(replay.estimateEulerUnwrapped(:, 1)), ...
    'LineWidth', 1.0);
grid on;
ylabel('roll (deg)');
legend({'reference', 'offline replay'}, 'Location', 'best');
title('Offline attitude comparison');
nexttile;
plot(reference.time, rad2deg(reference.euler(:, 2)), 'LineWidth', 1.1);
hold on;
plot(replay.time, rad2deg(replay.estimateEulerUnwrapped(:, 2)), ...
    'LineWidth', 1.0);
grid on;
ylabel('pitch (deg)');
legend({'reference', 'offline replay'}, 'Location', 'best');
nexttile;
plot(replay.time, rad2deg(replay.tiltErrorRad), 'LineWidth', 1.2);
hold on;
plot(replay.time, rad2deg(replay.onboardTiltErrorRad), 'LineWidth', 0.9);
grid on;
ylabel('tilt error (deg)');
xlabel('capture time (s)');
legend({'offline replay', 'captured attitude'}, 'Location', 'best');
print(fig, filePath, '-dpng', '-r120');
close(fig);
end

function fig = newReportFigure(position)
fig = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100, 100, position(1), position(2)]);
end

function plotDownsampled(time, values)
maximumPoints = 5000;
stride = max(1, ceil(numel(time)/maximumPoints));
rows = 1:stride:numel(time);
plot(time(rows), values(rows, :), 'LineWidth', 0.8);
end

function plotPowerSpectrogram(time, frequency, power, maximumFrequency)
powerDb = 10*log10(power + eps);
imagesc(time, frequency, powerDb);
axis xy;
ylim([0, maximumFrequency]);
finiteValues = powerDb(isfinite(powerDb));
if isempty(finiteValues)
    caxis([-100, 0]);
else
    upper = max(finiteValues);
    caxis([upper - 80, upper]);
end
colorbar;
ylabel('frequency (Hz)');
end

function writeMarkdownReport(filePath, figureNames, capture, analysis, ...
    replay, writeFigures)
lines = strings(0, 1);
lines(end + 1) = "# キャプチャ解析レポート";
lines(end + 1) = "";
lines(end + 1) = "解析結果を生成しました。振動スペクトル、単純間引きによる折り返し、車輪速度連動成分、オフライン姿勢再生を図と数値表で確認できます。";
lines(end + 1) = "";
lines(end + 1) = "## 概要";
lines(end + 1) = "";
lines(end + 1) = "| 項目 | 値 |";
lines(end + 1) = "|---|---:|";
lines(end + 1) = "| IMU行数 | " + string(numel(capture.imu.seq)) + " |";
lines(end + 1) = "| context行数 | " + string(numel(capture.ctx.seq)) + " |";
lines(end + 1) = "| 記録時間 [s] | " + formatNumber(capture.diagnostics.duration, 3) + " |";
lines(end + 1) = "| IMU欠落サンプル数 | " + string(capture.diagnostics.imu.missingCount) + " |";
lines(end + 1) = "| context欠落サンプル数 | " + string(capture.diagnostics.ctx.missingCount) + " |";
lines(end + 1) = "| FIFO overflow | " + string(capture.footer.fifoOverflow) + " |";
lines(end + 1) = "| FIFO dropped | " + string(capture.footer.fifoDropped) + " |";
lines(end + 1) = "| 再生傾斜誤差RMS [deg] | " + formatNumber(replay.errorSummary.tiltErrorRmsDeg, 4) + " |";
lines(end + 1) = "| 再生傾斜誤差最大 [deg] | " + formatNumber(replay.errorSummary.tiltErrorMaxDeg, 4) + " |";
lines(end + 1) = "| 記録姿勢との傾斜誤差RMS [deg] | " + formatNumber(replay.onboardErrorSummary.tiltErrorRmsDeg, 4) + " |";
lines(end + 1) = "";
lines(end + 1) = "## 図";
lines(end + 1) = "";
if writeFigures
    figureTitles = [
        "時系列", "PSD", "加速度スペクトログラム", ...
        "200 Hz単純間引きの折り返し", "車輪速度連動解析", "姿勢オフライン再生"];
    figureFiles = string({ ...
        figureNames.timeseries, figureNames.psd, figureNames.spectrogram, ...
        figureNames.aliasing, figureNames.wheelTracking, figureNames.attitudeReplay});
    for figureIndex = 1:numel(figureFiles)
        lines(end + 1) = "### " + figureTitles(figureIndex); %#ok<AGROW>
        lines(end + 1) = ""; %#ok<AGROW>
        lines(end + 1) = "![" + figureTitles(figureIndex) + "](" + ...
            figureFiles(figureIndex) + ")"; %#ok<AGROW>
        lines(end + 1) = ""; %#ok<AGROW>
    end
else
    lines(end + 1) = "図の生成はオプションで省略しました。";
    lines(end + 1) = "";
end
lines(end + 1) = "## 数値表";
lines(end + 1) = "";
lines(end + 1) = "- [summary.csv](summary.csv): キャプチャ品質と再生誤差の概要";
lines(end + 1) = "- [band_rms.csv](band_rms.csv): 0.5–5 / 5–30 / 30–100 / 100–416 Hz の軸別RMS";
lines(end + 1) = "- [aliasing.csv](aliasing.csv): 200 Hz単純間引きで0–100 Hzへ折り返す電力とRMS";
lines(end + 1) = "- [wheel_tracking.csv](wheel_tracking.csv): 車輪回転次数ごとの追従率・相関・突出量";
lines(end + 1) = "- [replay_error.csv](replay_error.csv): オフライン再生と記録姿勢の傾斜誤差";
lines(end + 1) = "- [sequence_gaps.csv](sequence_gaps.csv): 連番欠落箇所";
lines(end + 1) = "";
lines(end + 1) = "## 解析設定";
lines(end + 1) = "";
lines(end + 1) = "| 項目 | 値 |";
lines(end + 1) = "|---|---:|";
lines(end + 1) = "| IMU公称レート [Hz] | " + formatNumber(capture.meta.imuOdrHz, 6) + " |";
lines(end + 1) = "| context公称レート [Hz] | " + formatNumber(capture.meta.contextRateHz, 6) + " |";
lines(end + 1) = "| Welchセグメント長 [sample] | " + string(analysis.options.nfftWelch) + " |";
lines(end + 1) = "| スペクトログラムセグメント長 [sample] | " + string(analysis.options.nfftSpectrogram) + " |";
lines(end + 1) = "| 単純間引きレート [Hz] | " + formatNumber(analysis.alias.decimatedRateHz, 3) + " |";
lines(end + 1) = "";
lines(end + 1) = "データ品質の詳細は `summary.csv` と `sequence_gaps.csv` に記録しています。欠落箇所は連番とタイムスタンプの両方から確認できます。";
fid = fopen(filePath, 'w', 'n', 'UTF-8');
if fid < 0
    error('ballbot:CaptureReport:WriteFailed', ...
        'Could not open report.md for writing: %s', filePath);
end
cleanup = onCleanup(@() fclose(fid));
for lineIndex = 1:numel(lines)
    fprintf(fid, '%s\n', lines(lineIndex));
end
end

function text = formatNumber(value, digits)
if ~isfinite(value)
    text = "NaN";
else
    text = string(num2str(value, ['%.', num2str(digits), 'f']));
end
end
