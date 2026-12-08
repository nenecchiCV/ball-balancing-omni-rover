function filtered = ballbotZeroPhaseLowpass(values, sampleRateHz, ...
    cutoffHz, halfOrder)
%BALLBOTZEROPHASELOWPASS Zero-phase FIR low-pass filtering of columns.
%   Y = BALLBOTZEROPHASELOWPASS(X, FS, FC) filters each column of X with
%   a symmetric windowed-sinc FIR kernel.  Symmetric convolution has zero
%   group delay, so the result is suitable for non-causal offline attitude
%   estimation.  Reflection padding reduces the otherwise large edge
%   transient.  FC is the ideal low-pass prototype cutoff in Hz.
%
%   Y = BALLBOTZEROPHASELOWPASS(X, FS, FC, HALFORDER) overrides the
%   one-sided kernel length in samples.  The default is approximately two
%   cycles of FC and is shortened automatically for short inputs.
%
%   This function intentionally uses only fft-free direct convolution so it
%   remains independent of the Signal Processing Toolbox.

if nargin < 4
    halfOrder = [];
end
if isempty(values)
    filtered = values;
    return;
end
if ~(isscalar(sampleRateHz) && isfinite(sampleRateHz) && sampleRateHz > 0)
    error('ballbot:ZeroPhaseLowpass:InvalidSampleRate', ...
        'sampleRateHz must be a positive scalar.');
end
if ~(isscalar(cutoffHz) && isfinite(cutoffHz) && cutoffHz > 0)
    error('ballbot:ZeroPhaseLowpass:InvalidCutoff', ...
        'cutoffHz must be a positive scalar.');
end
if size(values, 1) < 3 || cutoffHz >= sampleRateHz/2
    filtered = values;
    return;
end

sampleCount = size(values, 1);
if isempty(halfOrder)
    halfOrder = max(8, ceil(2*sampleRateHz/cutoffHz));
end
if ~(isscalar(halfOrder) && isfinite(halfOrder) && halfOrder >= 1)
    error('ballbot:ZeroPhaseLowpass:InvalidOrder', ...
        'halfOrder must be a positive scalar.');
end
halfOrder = min(floor(halfOrder), floor((sampleCount - 1)/2));
if halfOrder < 1
    filtered = values;
    return;
end

n = (-halfOrder:halfOrder).';
normalizedCutoff = cutoffHz/sampleRateHz;
sincArgument = 2*normalizedCutoff*n;
kernel = ones(size(sincArgument));
nonzero = sincArgument ~= 0;
kernel(nonzero) = sin(pi*sincArgument(nonzero))./ ...
    (pi*sincArgument(nonzero));
kernel = 2*normalizedCutoff*kernel;
window = 0.54 + 0.46*cos(pi*n/halfOrder);
kernel = kernel.*window;
kernel = kernel/sum(kernel);

leftPad = flipud(values(2:halfOrder + 1, :));
rightPad = flipud(values(end - halfOrder:end - 1, :));
extended = [leftPad; values; rightPad];
filteredExtended = zeros(size(extended));
for channel = 1:size(values, 2)
    filteredExtended(:, channel) = conv(extended(:, channel), kernel, 'same');
end
filtered = filteredExtended(halfOrder + 1:halfOrder + sampleCount, :);
end
