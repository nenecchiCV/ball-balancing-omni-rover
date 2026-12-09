function ft = ballbotRollingResistance(u, p)
%BALLBOTROLLINGRESISTANCE Ball-ground rolling resistance force and torque.
%   u = [vx; vy; vz; wx; wy; wz; N] or [vx; vy; vz; wx; wy; wz; N; t]:
%   ball centre velocity and angular velocity resolved in the world
%   frame, the sensed ball-ground normal force, and optionally simulation
%   time [s].  Returns [F; T] (6x1), the external load applied at the
%   ball reference frame, expressed in world coordinates.
%
%   A real hollow ball rolling on the floor dissipates energy through
%   contact-patch hysteresis: a horizontal drag opposing translation
%   plus a small scrubbing torque on the vertical spin.  The point
%   contact in the plant resists only sliding, so without this term a
%   coasting ball kept its momentum forever -- the missing dissipation
%   behind the deceleration runaway.  Both components scale with the
%   sensed normal force, so the load vanishes when the ball is airborne.
%
%   When floor vibration is enabled, the support acceleration is coupled
%   to the plant as a contact-point excitation.  The force scale is
%   ballMass*acceleration, and the moment arm r=[0;0;-ballRadius] makes
%   the horizontal component act at the bottom contact instead of at the
%   ball centre.  Positive world acceleration therefore drives the ball
%   in the same direction as the imposed support acceleration.  This is
%   the reduced forcing counterpart of the floor acceleration also added
%   to the IMU observation path.

persistent playbackCache playbackCacheReady

bg = p.contact.ballGround;
N = u(7);
if ~isfinite(N) || N < 0
    N = 0;
end
vxy = u(1:2);
sv = norm(vxy);
if sv > 0
    fxy = -(bg.rollingFriction*N*tanh(sv/bg.rollingCriticalVelocity))* ...
        vxy/sv;
else
    fxy = [0; 0];
end
tz = -bg.spinScrubArm*N*tanh(u(6)/bg.spinScrubCriticalRate);
ft = [fxy(1); fxy(2); 0; 0; 0; tz];

if numel(u) < 8 || ~isfield(p, 'vibration') || N <= 0
    return
end
% The support excitation is a contact interaction: once the normal force
% is zero the moving floor cannot transmit force to an airborne ball.
time = u(8);
vibration = p.vibration;

if isempty(playbackCacheReady)
    playbackCacheReady = true;
    playbackCache = [];
    if isfield(vibration, 'playback') && vibration.playback.enabled
        playbackCache = ballbotVibrationPlaybackData( ...
            vibration.playback);
    end
end

supportAccel = zeros(3, 1);
if vibration.floor.enabled && vibration.floor.plantCouplingEnabled
    vibrationNoPlayback = vibration;
    vibrationNoPlayback.playback.enabled = false;
    supportAccel = supportAccel + ballbotFloorVibrationAccel( ...
        time, vibrationNoPlayback, [], false);
end
if vibration.playback.enabled && ...
        vibration.playback.plantCouplingEnabled
    vibrationNoFloor = vibration;
    vibrationNoFloor.floor.enabled = false;
    supportAccel = supportAccel + ballbotFloorVibrationAccel( ...
        time, vibrationNoFloor, playbackCache, true);
end
if nnz(supportAccel) == 0
    return
end

force = p.ball.mass*vibration.floor.plantAccelerationScale*supportAccel;
torque = cross([0; 0; -p.ball.radius], force);
ft = ft + [force; torque];
end
