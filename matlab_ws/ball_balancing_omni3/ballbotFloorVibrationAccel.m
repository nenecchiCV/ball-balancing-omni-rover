function accelWorld = ballbotFloorVibrationAccel(time, vibration, ...
    playback, includePlayback)
%BALLBOTFLOORVIBRATIONACCEL Synthetic/playback floor acceleration.
%   accelWorld = BALLBOTFLOORVIBRATIONACCEL(time, vibration) evaluates the
%   world-frame floor acceleration [m/s^2] at scalar time [s].  The
%   synthetic source is the superposition of damped second-order impulse
%   responses started by each footfall.  horizontalImpulseVelocity and
%   verticalImpulseVelocity are the floor-mode velocity increments [m/s]
%   per footfall, so the resulting waveform has both the walking-period
%   envelope and the floor natural-frequency ringing.
%
%   Optional PLAYBACK is the normalized struct returned by
%   ballbotVibrationPlaybackData.  When omitted, vibration.playback is
%   used directly.  accelWorld playback samples are added to the
%   synthetic waveform.

if nargin < 3
    playback = [];
end
if nargin < 4
    includePlayback = true;
end
accelWorld = zeros(3, 1);

if ~isstruct(vibration) || ~isfield(vibration, 'floor')
    return
end
floorVibration = vibration.floor;
if isfield(floorVibration, 'enabled') && floorVibration.enabled
    axisWorld = floorVibration.horizontalAxisWorld(:);
    axisNorm = norm(axisWorld);
    if axisNorm > 0
        axisWorld = axisWorld/axisNorm;
    else
        axisWorld = [1; 0; 0];
    end
    stepPeriod = 1/floorVibration.stepRateHz;
    horizontal = impulseTrainAcceleration(time, ...
        floorVibration.startTime, stepPeriod, ...
        floorVibration.horizontalImpulseVelocity, ...
        floorVibration.horizontalNaturalFrequencyHz, ...
        floorVibration.horizontalQ);
    vertical = impulseTrainAcceleration(time, ...
        floorVibration.startTime, stepPeriod, ...
        floorVibration.verticalImpulseVelocity, ...
        floorVibration.verticalNaturalFrequencyHz, ...
        floorVibration.verticalQ);
    accelWorld = horizontal*axisWorld + [0; 0; vertical];
end

if includePlayback && isstruct(vibration) && ...
        isfield(vibration, 'playback') && vibration.playback.enabled
    if isempty(playback)
        playback = vibration.playback;
    end
    [~, ~, playbackWorld] = ballbotVibrationPlaybackSample(time, playback);
    accelWorld = accelWorld + playbackWorld;
end
end

function acceleration = impulseTrainAcceleration(time, startTime, ...
    stepPeriod, impulseVelocity, frequencyHz, Q)
%IMPULSETRAINACCELERATION Sum post-impact floor-mode responses.
%   The impulsive footfall itself is represented by the oscillator
%   velocity increment it leaves behind; the infinite ideal impulse is
%   intentionally not part of the acceleration waveform.
if time < startTime || impulseVelocity == 0 || frequencyHz <= 0 || Q <= 0
    acceleration = 0;
    return
end
omega = 2*pi*frequencyHz;
zeta = 1/(2*Q);
dampedOmega = omega*sqrt(max(1 - zeta^2, eps));
stepCount = floor((time - startTime)/stepPeriod);
acceleration = 0;
for stepIndex = 0:stepCount
    tau = time - (startTime + stepIndex*stepPeriod);
    decay = exp(-zeta*omega*tau);
    displacement = impulseVelocity/dampedOmega*decay* ...
        sin(dampedOmega*tau);
    velocity = impulseVelocity*decay*(cos(dampedOmega*tau) - ...
        zeta*omega/dampedOmega*sin(dampedOmega*tau));
    acceleration = acceleration - omega^2*displacement - ...
        2*zeta*omega*velocity;
end
end
