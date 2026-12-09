function [positionOut, velocityOut, accelerationOut] = ...
    ballbotBaseExcitedSecondOrderStep(positionIn, velocityIn, ...
    inputAcceleration, sampleTime, frequencyHz, Q)
%BALLBOTBASEEXCITEDSECONDORDERSTEP Exact constant-input resonance step.
%   [positionOut, velocityOut, accelerationOut] =
%   BALLBOTBASEEXCITEDSECONDORDERSTEP(positionIn, velocityIn,
%   inputAcceleration, sampleTime, frequencyHz, Q) advances one axis of
%   the base-excited relative-coordinate oscillator
%     zdd + 2*zeta*omega*zd + omega^2*z = -inputAcceleration
%   by one sample, treating inputAcceleration as constant over the step.
%   accelerationOut is the absolute acceleration transmitted to the
%   mounted sensor, -omega^2*z - 2*zeta*omega*zd.  With zero initial
%   error the DC gain is one.  Q = 1/(2*zeta) and must exceed 1/2.

if frequencyHz <= 0 || Q <= 0.5
    error('ballbotBaseExcitedSecondOrderStep:invalidMode', ...
        'frequencyHz must be positive and Q must exceed 1/2');
end

omega = 2*pi*frequencyHz;
zeta = 1/(2*Q);
dampedOmega = omega*sqrt(1 - zeta^2);
cosTerm = cos(dampedOmega*sampleTime);
sinTerm = sin(dampedOmega*sampleTime);
decay = exp(-zeta*omega*sampleTime);
ratio = zeta*omega/dampedOmega;
a11 = decay*(cosTerm + ratio*sinTerm);
a12 = decay*sinTerm/dampedOmega;
a21 = -decay*omega^2*sinTerm/dampedOmega;
a22 = decay*(cosTerm - ratio*sinTerm);

steadyPosition = -inputAcceleration/omega^2;
relativePosition = positionIn - steadyPosition;
positionOut = steadyPosition + a11*relativePosition + a12*velocityIn;
velocityOut = a21*relativePosition + a22*velocityIn;
accelerationOut = -omega^2*positionOut - ...
    2*zeta*omega*velocityOut;
end
