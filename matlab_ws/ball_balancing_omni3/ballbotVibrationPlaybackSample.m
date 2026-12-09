function [accelBody, gyroBody, accelWorld] = ...
    ballbotVibrationPlaybackSample(time, playback)
%BALLBOTVIBRATIONPLAYBACKSAMPLE Interpolate measured vibration playback.
%   [accelBody, gyroBody, accelWorld] =
%   BALLBOTVIBRATIONPLAYBACKSAMPLE(time, playback) linearly interpolates
%   the normalized playback channels at scalar TIME [s].  accelBody is
%   additive IMU-frame specific force [m/s^2], gyroBody is additive
%   IMU-frame angular rate [rad/s], and accelWorld is world-frame floor
%   acceleration [m/s^2].  Missing channels and times outside the capture
%   return zero unless playback.loop is true.

accelBody = zeros(3, 1);
gyroBody = zeros(3, 1);
accelWorld = zeros(3, 1);
if ~isstruct(playback) || ~isfield(playback, 'enabled') || ...
        ~playback.enabled || ~isfield(playback, 'time') || ...
        isempty(playback.time)
    return
end

timeVector = playback.time(:);
if numel(timeVector) < 2
    return
end
sampleTime = time;
if isfield(playback, 'loop') && playback.loop
    span = timeVector(end) - timeVector(1);
    if span > 0
        sampleTime = timeVector(1) + mod(time - timeVector(1), span);
    end
elseif time < timeVector(1) || time > timeVector(end)
    return
end

if isfield(playback, 'accelBody') && ~isempty(playback.accelBody)
    accelBody = interpolateChannel(timeVector, playback.accelBody, ...
        sampleTime);
end
if isfield(playback, 'gyroBody') && ~isempty(playback.gyroBody)
    gyroBody = interpolateChannel(timeVector, playback.gyroBody, ...
        sampleTime);
end
if isfield(playback, 'accelWorld') && ~isempty(playback.accelWorld)
    accelWorld = interpolateChannel(timeVector, playback.accelWorld, ...
        sampleTime);
end
end

function value = interpolateChannel(timeVector, samples, sampleTime)
%INTERPOLATECHANNEL Linear interpolation of one Nx3 playback channel.
if size(samples, 1) ~= numel(timeVector) && ...
        size(samples, 2) == numel(timeVector)
    samples = samples.';
end
if size(samples, 1) ~= numel(timeVector)
    value = zeros(3, 1);
    return
end
value = interp1(timeVector, samples, sampleTime, 'linear').';
end
