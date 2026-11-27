
function [obs, info] = buildPandaObservation(robot, cfg, state)
%BUILDPANDAOBSERVATION Build the 15D tracking observation.

%% 1. Read episode state
q = state.q(:);
pTarget = state.targetPosition(:);
vTarget = state.targetVelocity(:);

k = state.stepCount;
h = double(state.finalWindowViolation);

assert(numel(q) == 7, "Expected seven arm joints.");
assert(numel(pTarget) == 3, "Target position must be 3D.");
assert(numel(vTarget) == 3, "Target velocity must be 3D.");

assert(k >= 0 && k <= cfg.maxSteps, ...
    "Invalid episode step.");

%% 2. Normalize joint angles
qMin = cfg.jointLimits.lower;
qMax = cfg.jointLimits.upper;

qNorm = 2*(q-qMin)./(qMax-qMin)-1;

%% 3. Calculate current TCP position
qGripper = cfg.fingerPositionEach*ones(2,1);

[T_B_TCP,~,~] = forwardKinematicsTCP( ...
    robot, q, cfg.T_F_TCP, qGripper);

pTCP = T_B_TCP(1:3,4);

%% 4. Calculate signed tracking error
% Positive error means the target is in the positive direction
% relative to the TCP.

trackingError = pTarget-pTCP;

eNorm = trackingError/cfg.observation.errorScale;

%% 5. Normalize target velocity
vNorm = vTarget/cfg.observation.velocityScale;

%% 6. Calculate episode phase
phase = k/cfg.observation.phaseScale;

%% 7. Assemble observation
obs = [ ...
    qNorm;
    eNorm;
    vNorm;
    phase;
    h];

obs = double(obs(:));

%% 8. Validate observation
assert(numel(obs) == cfg.observation.dimension, ...
    "Observation dimension mismatch.");

assert(all(isfinite(obs)), ...
    "Observation contains nonfinite values.");

%% 9. Return diagnostic information
info.tcpPosition = pTCP;
info.targetPosition = pTarget;
info.trackingError = trackingError;
info.trackingDistance = norm(trackingError);
info.targetVelocity = vTarget;
info.phase = phase;
info.finalWindowViolation = h;

end
