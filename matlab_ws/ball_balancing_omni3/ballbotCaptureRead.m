function capture = ballbotCaptureRead(filePath)
%BALLBOTCAPTUREREAD Read and validate a bbimu text capture.
%   CAPTURE = BALLBOTCAPTUREREAD(FILE) parses the text CSV emitted by the
%   issue-15 IMU FIFO capture.  Lines not starting exactly with "imu,",
%   "ctx," or "bbimu," are ignored so capture text pasted from a shell may
%   contain prompts, echoes and status messages.  Every targeted line is
%   checked against the version-1 column layout.  IMU integer LSB values
%   are converted to SI units using the two required metadata scales.
%
%   The returned struct has these principal fields:
%     meta      version, nominal rates, accel/gyro LSB scales
%     imu       tUs, seq, time [s], accelLsb/gyroLsb, accel [m/s^2],
%               gyro [rad/s], flags, ctxSeq
%     ctx       tUs, seq, time [s], wheelRate [rad/s], motorCmd,
%               attitude [rad] as [roll pitch yaw]
%     footer    sample and error counters from bbimu,end
%     diagnostics  sequence gaps, timestamp statistics, count consistency
%
%   Sequence gaps and count mismatches are reported in diagnostics rather
%   than rejected: they are precisely the missing-sample evidence this
%   offline tool is meant to expose.  Non-integer fields, reversed
%   timestamps, duplicate/regressing sequence numbers, malformed key/value
%   pairs and out-of-range int16 LSB values are format errors.

if nargin < 1 || ~(ischar(filePath) || isstring(filePath))
    error('ballbot:CaptureRead:InvalidInput', ...
        'A capture file path is required.');
end
filePath = char(filePath);
if exist(filePath, 'file') ~= 2
    error('ballbot:CaptureRead:FileNotFound', ...
        'Capture file not found: %s', filePath);
end

rawText = fileread(filePath);
lines = regexp(rawText, '\r\n|\n|\r', 'split');
if ~isempty(lines) && isempty(lines{end})
    lines(end) = [];
end

isImuLine = strncmp(lines, 'imu,', 4);
isCtxLine = strncmp(lines, 'ctx,', 4);
isBbimuLine = strncmp(lines, 'bbimu,', 6);
imuCapacity = nnz(isImuLine);
ctxCapacity = nnz(isCtxLine);

imuRaw = zeros(max(imuCapacity, 1), 10);
ctxRaw = zeros(max(ctxCapacity, 1), 11);
imuLineNumber = zeros(max(imuCapacity, 1), 1);
ctxLineNumber = zeros(max(ctxCapacity, 1), 1);
imuCount = 0;
ctxCount = 0;

sawBegin = false;
sawEnd = false;
beginLine = 0;
endLine = 0;
metaSeen = false(1, 2);
metaLine = zeros(1, 2);
version = NaN;
imuOdrHz = NaN;
contextRateHz = NaN;
accelScale = NaN;
gyroScale = NaN;
footerValues = zeros(1, 5);
firstTimestamp = [];
lastTimestamp = -Inf;

for lineIndex = 1:numel(lines)
    line = lines{lineIndex};
    if isempty(line) || ~(isImuLine(lineIndex) || ...
            isCtxLine(lineIndex) || isBbimuLine(lineIndex))
        continue;
    end
    tokens = strsplit(line, ',', 'CollapseDelimiters', false);
    if isImuLine(lineIndex)
        requireHeaderComplete(sawBegin, sawEnd, metaSeen, lineIndex, 'imu');
        if numel(tokens) ~= 11
            malformed(lineIndex, 'imu rows must have exactly 11 comma-separated fields');
        end
        values = zeros(1, 10);
        values(1) = parseInteger(tokens{2}, lineIndex, 't_us', ...
            0, 2^53 - 1);
        values(2) = parseInteger(tokens{3}, lineIndex, 'seq', ...
            0, 2^53 - 1);
        for axisIndex = 1:6
            values(2 + axisIndex) = parseInteger( ...
                tokens{3 + axisIndex}, lineIndex, 'IMU LSB value', ...
                -32768, 32767);
        end
        values(9) = parseInteger(tokens{10}, lineIndex, 'flags', ...
            0, 4294967295);
        values(10) = parseInteger(tokens{11}, lineIndex, 'ctx_seq', ...
            -1, 2^53 - 1);
        [firstTimestamp, lastTimestamp] = checkGlobalTimestamp( ...
            values(1), firstTimestamp, lastTimestamp, lineIndex);
        imuCount = imuCount + 1;
        imuRaw(imuCount, :) = values;
        imuLineNumber(imuCount) = lineIndex;
    elseif isCtxLine(lineIndex)
        requireHeaderComplete(sawBegin, sawEnd, metaSeen, lineIndex, 'ctx');
        if numel(tokens) ~= 12
            malformed(lineIndex, 'ctx rows must have exactly 12 comma-separated fields');
        end
        values = zeros(1, 11);
        values(1) = parseInteger(tokens{2}, lineIndex, 't_us', ...
            0, 2^53 - 1);
        values(2) = parseInteger(tokens{3}, lineIndex, 'seq', ...
            0, 2^53 - 1);
        for valueIndex = 1:9
            values(2 + valueIndex) = parseFloat( ...
                tokens{3 + valueIndex}, lineIndex, 'ctx value');
        end
        [firstTimestamp, lastTimestamp] = checkGlobalTimestamp( ...
            values(1), firstTimestamp, lastTimestamp, lineIndex);
        ctxCount = ctxCount + 1;
        ctxRaw(ctxCount, :) = values;
        ctxLineNumber(ctxCount) = lineIndex;
    else
        if numel(tokens) < 2
            malformed(lineIndex, 'bbimu rows must have a record type');
        end
        recordType = tokens{2};
        switch recordType
            case 'begin'
                if sawBegin
                    malformed(lineIndex, 'duplicate bbimu,begin record');
                end
                if sawEnd
                    malformed(lineIndex, 'bbimu,begin appears after bbimu,end');
                end
                if numel(tokens) ~= 5
                    malformed(lineIndex, 'begin record must be bbimu,begin,version=1,imu_odr_hz=<f>,context_rate_hz=<f>');
                end
                pair1 = parseKeyValue(tokens{3}, lineIndex);
                pair2 = parseKeyValue(tokens{4}, lineIndex);
                pair3 = parseKeyValue(tokens{5}, lineIndex);
                if ~strcmp(pair1{1}, 'version') || ...
                        ~strcmp(pair2{1}, 'imu_odr_hz') || ...
                        ~strcmp(pair3{1}, 'context_rate_hz')
                    malformed(lineIndex, 'begin keys must be version, imu_odr_hz, context_rate_hz in this order');
                end
                version = parseFloat(pair1{2}, lineIndex, 'version');
                if version ~= 1
                    malformed(lineIndex, 'only capture version=1 is supported');
                end
                imuOdrHz = parseFloat(pair2{2}, lineIndex, 'imu_odr_hz');
                contextRateHz = parseFloat(pair3{2}, lineIndex, 'context_rate_hz');
                if ~(imuOdrHz > 0) || ~(contextRateHz > 0)
                    malformed(lineIndex, 'nominal rates must be positive');
                end
                sawBegin = true;
                beginLine = lineIndex;
            case 'meta'
                if ~sawBegin
                    malformed(lineIndex, 'bbimu,meta appears before bbimu,begin');
                end
                if sawEnd
                    malformed(lineIndex, 'bbimu,meta appears after bbimu,end');
                end
                if imuCount > 0 || ctxCount > 0
                    malformed(lineIndex, 'bbimu,meta must precede data rows');
                end
                if numel(tokens) ~= 3
                    malformed(lineIndex, 'meta record must be bbimu,meta,<key>=<float>');
                end
                pair = parseKeyValue(tokens{3}, lineIndex);
                scaleValue = parseFloat(pair{2}, lineIndex, pair{1});
                if ~(scaleValue > 0)
                    malformed(lineIndex, 'metadata scales must be positive');
                end
                switch pair{1}
                    case 'accel_scale_mps2_per_lsb'
                        if metaSeen(1)
                            malformed(lineIndex, 'duplicate accel_scale_mps2_per_lsb metadata');
                        end
                        metaSeen(1) = true;
                        metaLine(1) = lineIndex;
                        accelScale = scaleValue;
                    case 'gyro_scale_radps_per_lsb'
                        if metaSeen(2)
                            malformed(lineIndex, 'duplicate gyro_scale_radps_per_lsb metadata');
                        end
                        metaSeen(2) = true;
                        metaLine(2) = lineIndex;
                        gyroScale = scaleValue;
                    otherwise
                        malformed(lineIndex, ['unsupported metadata key: ' pair{1}]);
                end
            case 'end'
                if ~sawBegin
                    malformed(lineIndex, 'bbimu,end appears before bbimu,begin');
                end
                if sawEnd
                    malformed(lineIndex, 'duplicate bbimu,end record');
                end
                if ~all(metaSeen)
                    malformed(lineIndex, 'bbimu,end appears before both scale metadata records');
                end
                if numel(tokens) ~= 7
                    malformed(lineIndex, 'end record must have samples, fifo_overflow, fifo_dropped, control_overrun and i2c_error');
                end
                expectedKeys = {'samples', 'fifo_overflow', 'fifo_dropped', ...
                    'control_overrun', 'i2c_error'};
                for keyIndex = 1:5
                    pair = parseKeyValue(tokens{2 + keyIndex}, lineIndex);
                    if ~strcmp(pair{1}, expectedKeys{keyIndex})
                        malformed(lineIndex, 'end-record keys are missing or out of order');
                    end
                    footerValues(keyIndex) = parseInteger(pair{2}, ...
                        lineIndex, pair{1}, 0, 2^53 - 1);
                end
                sawEnd = true;
                endLine = lineIndex;
            otherwise
                malformed(lineIndex, ['unsupported bbimu record type: ' recordType]);
        end
    end
end

if ~sawBegin
    error('ballbot:CaptureRead:MalformedCapture', ...
        'capture has no bbimu,begin record');
end
if ~all(metaSeen)
    error('ballbot:CaptureRead:MalformedCapture', ...
        'capture is missing one or both scale metadata records');
end
if ~sawEnd
    error('ballbot:CaptureRead:MalformedCapture', ...
        'capture has no bbimu,end record');
end
if imuCount < 1
    error('ballbot:CaptureRead:MalformedCapture', ...
        'capture has no imu rows');
end
if ctxCount < 1
    error('ballbot:CaptureRead:MalformedCapture', ...
        'capture has no ctx rows');
end

imuRaw = imuRaw(1:imuCount, :);
ctxRaw = ctxRaw(1:ctxCount, :);
imuLineNumber = imuLineNumber(1:imuCount);
ctxLineNumber = ctxLineNumber(1:ctxCount);

imuSeq = imuRaw(:, 2);
ctxSeq = ctxRaw(:, 2);
validateStreamTimestamps(imuRaw(:, 1), imuLineNumber, 'imu');
validateStreamTimestamps(ctxRaw(:, 1), ctxLineNumber, 'ctx');

timeZeroUs = min(imuRaw(1, 1), ctxRaw(1, 1));
imuTime = (imuRaw(:, 1) - timeZeroUs)*1.0e-6;
ctxTime = (ctxRaw(:, 1) - timeZeroUs)*1.0e-6;

imuInfo = sequenceDiagnostics(imuSeq, imuTime, imuOdrHz);
ctxInfo = sequenceDiagnostics(ctxSeq, ctxTime, contextRateHz);
validateSequenceOrdering(imuSeq, imuLineNumber, 'imu');
validateSequenceOrdering(ctxSeq, ctxLineNumber, 'ctx');

maxCtxSeq = max(ctxSeq);
ctxSeqPresent = false(maxCtxSeq + 1, 1);
ctxSeqPresent(ctxSeq + 1) = true;
associatedReference = imuRaw(:, 10) >= 0;
referencedSeq = imuRaw(associatedReference, 10);
missingReferenceCount = 0;
futureReferenceCount = 0;
maxReferencedSeq = -1;
if ~isempty(referencedSeq)
    maxReferencedSeq = max(referencedSeq);
    knownReference = referencedSeq <= maxCtxSeq;
    knownSeq = referencedSeq(knownReference);
    if ~isempty(knownSeq)
        missingReferenceCount = nnz(~ctxSeqPresent(knownSeq + 1));
    end
    futureReferenceCount = nnz(~knownReference);
end
ctxReference = struct( ...
    'unassociatedCount', nnz(~associatedReference), ...
    'missingCount', missingReferenceCount, ...
    'futureCount', futureReferenceCount, ...
    'maxReferencedSeq', maxReferencedSeq);

capture = struct();
capture.filePath = filePath;
capture.meta = struct( ...
    'version', version, ...
    'imuOdrHz', imuOdrHz, ...
    'contextRateHz', contextRateHz, ...
    'accelScaleMps2PerLsb', accelScale, ...
    'gyroScaleRadpsPerLsb', gyroScale, ...
    'beginLine', beginLine, ...
    'endLine', endLine, ...
    'metaLines', metaLine);
capture.imu = struct( ...
    'tUs', imuRaw(:, 1), ...
    'seq', imuSeq, ...
    'time', imuTime, ...
    'accelLsb', imuRaw(:, 3:5), ...
    'gyroLsb', imuRaw(:, 6:8), ...
    'flags', imuRaw(:, 9), ...
    'ctxSeq', imuRaw(:, 10), ...
    'accel', imuRaw(:, 3:5)*accelScale, ...
    'gyro', imuRaw(:, 6:8)*gyroScale);
capture.ctx = struct( ...
    'tUs', ctxRaw(:, 1), ...
    'seq', ctxSeq, ...
    'time', ctxTime, ...
    'wheelRate', ctxRaw(:, 3:5), ...
    'motorCmd', ctxRaw(:, 6:8), ...
    'attitude', ctxRaw(:, 9:11));
capture.footer = struct( ...
    'samples', footerValues(1), ...
    'fifoOverflow', footerValues(2), ...
    'fifoDropped', footerValues(3), ...
    'controlOverrun', footerValues(4), ...
    'i2cError', footerValues(5));
capture.diagnostics = struct( ...
    'timeZeroUs', timeZeroUs, ...
    'duration', max(max(imuTime), max(ctxTime)), ...
    'imu', imuInfo, ...
    'ctx', ctxInfo, ...
    'ctxReference', ctxReference, ...
    'footerImuCountDelta', footerValues(1) - imuCount, ...
    'measuredImuRateHz', rateFromTimestamps(imuTime), ...
    'measuredContextRateHz', rateFromTimestamps(ctxTime));
end

function requireHeaderComplete(sawBegin, sawEnd, metaSeen, lineIndex, rowType)
if ~sawBegin
    malformed(lineIndex, [rowType ' row appears before bbimu,begin']);
end
if sawEnd
    malformed(lineIndex, [rowType ' row appears after bbimu,end']);
end
if ~all(metaSeen)
    malformed(lineIndex, [rowType ' row appears before both scale metadata records']);
end
end

function [firstTimestamp, lastTimestamp] = checkGlobalTimestamp( ...
    timestamp, firstTimestamp, lastTimestamp, lineIndex)
if isempty(firstTimestamp)
    firstTimestamp = timestamp;
end
if timestamp < lastTimestamp
    malformed(lineIndex, 't_us decreases in capture order');
end
lastTimestamp = timestamp;
end

function validateStreamTimestamps(tUs, lineNumbers, streamName)
if numel(tUs) < 2
    return;
end
decreasing = find(diff(tUs) <= 0, 1);
if ~isempty(decreasing)
    error('ballbot:CaptureRead:MalformedCapture', ...
        'line %d: %s t_us is not strictly increasing within the stream', ...
        lineNumbers(decreasing + 1), streamName);
end
end

function validateSequenceOrdering(seq, lineNumbers, streamName)
if seq(1) ~= 0
    error('ballbot:CaptureRead:MalformedCapture', ...
        'line %d: %s seq must start at 0', lineNumbers(1), streamName);
end
if numel(seq) < 2
    return;
end
bad = find(diff(seq) < 1, 1);
if ~isempty(bad)
    error('ballbot:CaptureRead:MalformedCapture', ...
        'line %d: %s seq duplicates or regresses', ...
        lineNumbers(bad + 1), streamName);
end
end

function info = sequenceDiagnostics(seq, time, nominalRateHz)
nominalDt = 1/nominalRateHz;
info = struct();
info.rowCount = numel(seq);
info.firstSeq = seq(1);
info.lastSeq = seq(end);
if numel(seq) > 1
    steps = diff(seq);
    gapRows = find(steps > 1);
    info.gapCount = numel(gapRows);
    info.missingCount = sum(steps(gapRows) - 1);
    info.gapAfterRow = gapRows;
    info.gapBeforeSeq = seq(gapRows);
    info.gapAfterSeq = seq(gapRows + 1);
    dt = diff(time);
    info.dtMedian = median(dt);
    info.dtMin = min(dt);
    info.dtMax = max(dt);
    info.timeGapRows = find(dt > 1.5*nominalDt);
    info.timeGapCount = numel(info.timeGapRows);
else
    info.gapCount = 0;
    info.missingCount = 0;
    info.gapAfterRow = zeros(0, 1);
    info.gapBeforeSeq = zeros(0, 1);
    info.gapAfterSeq = zeros(0, 1);
    info.dtMedian = NaN;
    info.dtMin = NaN;
    info.dtMax = NaN;
    info.timeGapRows = zeros(0, 1);
    info.timeGapCount = 0;
end
[bestStart, bestEnd] = longestContiguousRun(seq);
info.longestContiguousStartRow = bestStart;
info.longestContiguousEndRow = bestEnd;
info.longestContiguousCount = bestEnd - bestStart + 1;
info.expectedCountFromSeq = info.lastSeq - info.firstSeq + 1;
end

function [bestStart, bestEnd] = longestContiguousRun(seq)
bestStart = 1;
bestEnd = 1;
runStart = 1;
for row = 2:numel(seq)
    if seq(row) ~= seq(row - 1) + 1
        if row - 1 - runStart > bestEnd - bestStart
            bestStart = runStart;
            bestEnd = row - 1;
        end
        runStart = row;
    end
end
if numel(seq) - runStart > bestEnd - bestStart
    bestStart = runStart;
    bestEnd = numel(seq);
end
end

function rate = rateFromTimestamps(time)
if numel(time) < 2 || time(end) <= time(1)
    rate = NaN;
else
    rate = (numel(time) - 1)/(time(end) - time(1));
end
end

function pair = parseKeyValue(token, lineIndex)
parts = strsplit(token, '=', 'CollapseDelimiters', false);
if numel(parts) ~= 2 || isempty(parts{1}) || isempty(parts{2})
    malformed(lineIndex, 'expected a key=value token');
end
pair = parts;
end

function value = parseFloat(token, lineIndex, name)
if isempty(regexp(token, '^[+-]?(\d+(\.\d*)?|\.\d+)([eE][+-]?\d+)?$', 'once'))
    malformed(lineIndex, [name ' is not a finite decimal float: ' token]);
end
value = str2double(token);
if ~isfinite(value)
    malformed(lineIndex, [name ' is not finite: ' token]);
end
end

function value = parseInteger(token, lineIndex, name, minimum, maximum)
if isempty(regexp(token, '^[+-]?\d+$', 'once'))
    malformed(lineIndex, [name ' is not an integer: ' token]);
end
value = str2double(token);
if ~isfinite(value) || value < minimum || value > maximum
    malformed(lineIndex, [name ' is out of range: ' token]);
end
end

function malformed(lineIndex, message)
error('ballbot:CaptureRead:MalformedCapture', ...
    'line %d: %s', lineIndex, message);
end
