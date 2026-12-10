function nextState = ballbotEstimatorStartOperationState(previousState)
%BALLBOTESTIMATORSTARTOPERATIONSTATE State transition at START_OPERATION.
%   Preserve the converged STANDBY attitude quaternion, gyro biases, and
%   low-motion qualification across the transition to OPERATING.  Clear
%   only translational/integrator-type dynamic states that can accumulate
%   while the machine is handled in STANDBY: world velocity, ball rate,
%   and rover-ball relative position.  The error-state covariance is a
%   persistent estimator internal and is intentionally not reset here;
%   this is the canonical MATLAB behavior for the firmware port in #27.
%
%   The forced operating-state attitude reseed is deliberately absent:
%   accelerometer window seeding is a startup/standby convergence step,
%   not a START_OPERATION reset.

if numel(previousState) ~= 14
    error('ballbot:EstimatorStartOperationState:InvalidState', ...
        'previousState must have 14 elements.');
end
nextState = previousState(:);
nextState(5:12) = 0;
end
