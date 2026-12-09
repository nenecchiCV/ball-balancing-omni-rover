function aligned = ballbotCaptureAlign(capture)
%BALLBOTCAPTUREALIGN Align IMU and control-context sample streams.
%   ALIGNED = BALLBOTCAPTUREALIGN(CAPTURE) resolves the ctx_seq reference
%   carried by every IMU row against the context rows and exposes both
%   directions of the timestamp relationship.  Times are the common
%   capture-relative seconds produced by ballbotCaptureRead.
%
%   Important fields:
%     imuToCtxIndex           context row selected by each IMU ctx_seq
%                             (NaN when that context row is absent)
%     imuToCtxTimeOffset      imu.time - ctx.time for the selected row
%     wheelRateOnImu          context wheel-rate sample held on the IMU grid
%     ctxToImuPreviousIndex   latest IMU row at or before each ctx time
%     ctxToImuNearestIndex    nearest IMU row to each ctx time
%
%   The function does not fabricate missing rows.  It marks absent ctx_seq
%   references with NaN so downstream analysis can distinguish a real
%   control association from interpolation.

if ~isstruct(capture) || ~isfield(capture, 'imu') || ~isfield(capture, 'ctx')
    error('ballbot:CaptureAlign:InvalidInput', ...
        'A capture struct from ballbotCaptureRead is required.');
end

imu = capture.imu;
ctx = capture.ctx;
maxCtxSeq = max(ctx.seq);
ctxIndexBySeq = nan(maxCtxSeq + 1, 1);
ctxIndexBySeq(ctx.seq + 1) = (1:numel(ctx.seq)).';

referenced = imu.ctxSeq >= 0 & imu.ctxSeq <= maxCtxSeq;
imuToCtxIndex = nan(size(imu.ctxSeq));
lookupIndex = min(imu.ctxSeq(referenced), maxCtxSeq) + 1;
imuToCtxIndex(referenced) = ctxIndexBySeq(lookupIndex);
validAssociation = ~isnan(imuToCtxIndex);

imuToCtxTimeOffset = nan(size(imu.time));
imuToCtxTimeOffset(validAssociation) = imu.time(validAssociation) - ...
    ctx.time(imuToCtxIndex(validAssociation));

wheelRateOnImu = nan(numel(imu.time), 3);
motorCmdOnImu = nan(numel(imu.time), 3);
contextAttitudeOnImu = nan(numel(imu.time), 3);
wheelRateOnImu(validAssociation, :) = ...
    ctx.wheelRate(imuToCtxIndex(validAssociation), :);
motorCmdOnImu(validAssociation, :) = ...
    ctx.motorCmd(imuToCtxIndex(validAssociation), :);
contextAttitudeOnImu(validAssociation, :) = ...
    ctx.attitude(imuToCtxIndex(validAssociation), :);

imuEdgeTimes = [imu.time(:); Inf];
ctxToImuPreviousIndex = discretize(ctx.time, imuEdgeTimes);
ctxToImuPreviousIndex = double(ctxToImuPreviousIndex);
imuSampleIndex = (1:numel(imu.time)).';
ctxToImuNearestIndex = interp1(imu.time, imuSampleIndex, ctx.time, ...
    'nearest', NaN);
ctxToImuTimeOffsetPrevious = nan(size(ctx.time));
validPrevious = ~isnan(ctxToImuPreviousIndex) & ctxToImuPreviousIndex >= 1;
ctxToImuTimeOffsetPrevious(validPrevious) = ctx.time(validPrevious) - ...
    imu.time(ctxToImuPreviousIndex(validPrevious));

validOffset = imuToCtxTimeOffset(validAssociation);
if isempty(validOffset)
    offsetStats = struct('median', NaN, 'min', NaN, 'max', NaN, ...
        'medianAbs', NaN);
else
    offsetStats = struct( ...
        'median', median(validOffset), ...
        'min', min(validOffset), ...
        'max', max(validOffset), ...
        'medianAbs', median(abs(validOffset)));
end

aligned = struct();
aligned.timeZeroUs = capture.diagnostics.timeZeroUs;
aligned.imu = imu;
aligned.ctx = ctx;
aligned.imuToCtxIndex = imuToCtxIndex;
aligned.imuToCtxValid = validAssociation;
aligned.imuToCtxTimeOffset = imuToCtxTimeOffset;
aligned.wheelRateOnImu = wheelRateOnImu;
aligned.motorCmdOnImu = motorCmdOnImu;
aligned.contextAttitudeOnImu = contextAttitudeOnImu;
aligned.ctxToImuPreviousIndex = ctxToImuPreviousIndex;
aligned.ctxToImuNearestIndex = ctxToImuNearestIndex;
aligned.ctxToImuTimeOffsetPrevious = ctxToImuTimeOffsetPrevious;
unassociatedReference = imu.ctxSeq < 0;
aligned.diagnostics = struct( ...
    'validCtxReferenceCount', nnz(validAssociation), ...
    'unassociatedCtxReferenceCount', nnz(unassociatedReference), ...
    'missingCtxReferenceCount', nnz(~validAssociation & ~unassociatedReference), ...
    'validCtxReferenceFraction', nnz(validAssociation)/numel(imu.time), ...
    'imuToCtxOffset', offsetStats, ...
    'ctxRowsWithoutPreviousImu', nnz(~validPrevious), ...
    'ctxSequenceGapCount', capture.diagnostics.ctx.gapCount, ...
    'imuSequenceGapCount', capture.diagnostics.imu.gapCount);
end
