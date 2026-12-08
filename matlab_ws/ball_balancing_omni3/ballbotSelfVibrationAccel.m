function accelBody = ballbotSelfVibrationAccel(time, ...
    wheelDisplacement, wheelRate, vibration)
%BALLBOTSELFVIBRATIONACCEL Wheel-speed-linked body-frame vibration.
%   accelBody = BALLBOTSELFVIBRATIONACCEL(time, wheelDisplacement,
%   wheelRate, vibration) returns the self-excited acceleration [m/s^2]
%   in the IMU/body frame.  The roller pass phase is
%   rollerCount*wheelDisplacement, so reversing the wheel reverses the
%   phase sweep.  rollerAmplitude is the amplitude scale at
%   referenceWheelSpeed; the PWM component is a speed-scaled sinusoid at
%   pwmFrequencyHz and is intended for aliasing analysis at the IMU ODR.

accelBody = zeros(3, 1);
if ~isstruct(vibration) || ~isfield(vibration, 'self') || ...
        ~vibration.self.enabled
    return
end

self = vibration.self;
wheelDisplacement = wheelDisplacement(:);
wheelRate = wheelRate(:);
reference = max(abs(self.referenceWheelSpeed), eps);

rollerAxis = self.rollerAxisBody(:);
if norm(rollerAxis) > 0
    rollerAxis = rollerAxis/norm(rollerAxis);
else
    rollerAxis = [0; 0; 1];
end
harmonicCount = min(numel(self.rollerHarmonics), ...
    numel(self.rollerHarmonicGain));
rollerAcceleration = 0;
for wheelIndex = 1:min(3, numel(wheelRate))
    speedScale = abs(wheelRate(wheelIndex))/reference;
    phase = self.rollerCount*wheelDisplacement(wheelIndex);
    harmonicSum = 0;
    for harmonicIndex = 1:harmonicCount
        harmonic = self.rollerHarmonics(harmonicIndex);
        harmonicSum = harmonicSum + ...
            self.rollerHarmonicGain(harmonicIndex)* ...
            sin(harmonic*phase);
    end
    rollerAcceleration = rollerAcceleration + ...
        speedScale*harmonicSum/3;
end
accelBody = accelBody + rollerAxis* ...
    self.rollerAmplitude*rollerAcceleration;

pwmAxis = self.pwmAxisBody(:);
if norm(pwmAxis) > 0
    pwmAxis = pwmAxis/norm(pwmAxis);
else
    pwmAxis = [1; 0; 0];
end
meanSpeedScale = mean(abs(wheelRate))/reference;
pwmAcceleration = self.pwmAmplitude*meanSpeedScale* ...
    sin(2*pi*self.pwmFrequencyHz*time);
accelBody = accelBody + pwmAxis*pwmAcceleration;
end
