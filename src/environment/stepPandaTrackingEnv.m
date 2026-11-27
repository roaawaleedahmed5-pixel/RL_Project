
function [nextObservation, reward, isDone, LoggedSignals] = ...
    stepPandaTrackingEnv(action, LoggedSignals, robot, cfg, skipPairs)
%STEPPANDATRACKINGENV Execute one Panda tracking transition.

%% 1. Validate environment state

if nargin < 5 || isempty(skipPairs)
    skipPairs = pandaCollisionSkipPairs(robot);
end

assert(~LoggedSignals.isDone, ...
    "Cannot step an already terminated episode.");

assert(LoggedSignals.stepCount < cfg.maxSteps, ...
    "Maximum episode length reached.");

assert(cfg.action.clipRawAction);
assert(cfg.termination.onSafetyFailure);
assert(cfg.termination.onMaxSteps);

assert(cfg.failure.jointLimit && ...
       cfg.failure.selfCollision && ...
       cfg.failure.invalidNumericState && ...
       cfg.failure.tcpOutsideWorkspace, ...
       "All configured safety checks must be enabled.");

%% 2. Read current state

qCurrent = double(LoggedSignals.q(:));

targetCurrent = double(LoggedSignals.targetPosition(:));
targetVelocity = double(LoggedSignals.targetVelocity(:));

targetSpeed = double(LoggedSignals.targetSpeed);
targetDirection = double(LoggedSignals.targetDirection(:));

currentStep = LoggedSignals.stepCount;
nextStep = currentStep + 1;

assert(numel(qCurrent)==7);
assert(numel(targetCurrent)==3);
assert(numel(targetVelocity)==3);
assert(numel(targetDirection)==3);
assert(all(isfinite(qCurrent)));

qGripper = cfg.fingerPositionEach*ones(2,1);

[TCurrent,~,~] = forwardKinematicsTCP( ...
    robot,qCurrent,cfg.T_F_TCP,qGripper);

tcpCurrent = TCurrent(1:3,4);

assert(all(isfinite(tcpCurrent)), ...
    "Current TCP position is invalid.");

%% 3. Initialize diagnostic variables

rawAction = nan(7,1);
clippedAction = nan(7,1);
appliedAction = zeros(7,1);

candidateQ = nan(7,1);
candidateTCP = nan(3,1);

collisionPairs = table();

actionWasClipped = false;

jointLimitViolation = false;
selfCollision = false;
tcpWorkspaceViolation = false;
invalidNumericState = false;

failureReason = "none";

targetNext = targetCurrent;

%% 4. Validate action

actionValid = isnumeric(action) && ...
    numel(action)==7 && isreal(action);

if actionValid

    rawAction = double(action(:));

    actionValid = all(isfinite(rawAction));

end

%% 5. Validate fixed target motion

speedRange = cfg.reset.full.speedRange(:);

targetMotionValid = ...
    isscalar(targetSpeed) && ...
    isreal(targetSpeed) && ...
    isfinite(targetSpeed) && ...
    targetSpeed >= speedRange(1)-1e-12 && ...
    targetSpeed <= min(speedRange(2),0.01)+1e-12 && ...
    all(isfinite(targetDirection)) && ...
    all(isfinite(targetVelocity)) && ...
    all(isfinite(targetCurrent)) && ...
    abs(norm(targetDirection)-1)<1e-8 && ...
    norm(targetDirection-cfg.target.direction(:))<1e-8 && ...
    norm(targetVelocity-targetSpeed*targetDirection)<1e-10;

%% 6. Clip action and calculate candidate configuration

if actionValid

    clippedAction = min(max(rawAction,cfg.action.lower(:)), ...
        cfg.action.upper(:));

    actionWasClipped = any( ...
        abs(rawAction-clippedAction)>1e-12);

    candidateQ = qCurrent + clippedAction;

end

if ~actionValid || ~targetMotionValid

    invalidNumericState = true;
    failureReason = "invalid_numeric_state";

else

    % The target moves independently of the robot action.
    % Advance it exactly once.

    targetNext = targetCurrent + cfg.dt*targetVelocity;

end

%% 7. Check candidate numerical validity

if failureReason == "none"

    if ~all(isfinite(candidateQ)) || ...
            ~all(isfinite(targetNext))

        invalidNumericState = true;
        failureReason = "invalid_numeric_state";

    end

end

%% 8. Check joint limits

if failureReason == "none"

    lower = cfg.jointLimits.lower(:);
    upper = cfg.jointLimits.upper(:);

    jointLimitViolation = any( ...
        candidateQ < lower-1e-12 | ...
        candidateQ > upper+1e-12);

    if jointLimitViolation

        failureReason = "joint_limit";

    end

end

%% 9. Check self-collision

if failureReason == "none"

    qFullCandidate = [candidateQ;qGripper];

    [collisionPairs,collisionFlags] = ...
        listSelfCollisionPairs( ...
        robot,qFullCandidate,skipPairs);

    selfCollision = any(collisionFlags(:));

    if selfCollision

        failureReason = "self_collision";

    end

end

%% 10. Calculate candidate TCP and check workspace

if failureReason == "none"

    [TCandidate,~,~] = forwardKinematicsTCP( ...
        robot,candidateQ,cfg.T_F_TCP,qGripper);

    if ~all(isfinite(TCandidate(:)))

        invalidNumericState = true;
        failureReason = "invalid_numeric_state";

    else

        candidateTCP = TCandidate(1:3,4);

        lowerBox = cfg.box(:,1);
        upperBox = cfg.box(:,2);

        tcpWorkspaceViolation = any( ...
            candidateTCP < lowerBox-1e-12 | ...
            candidateTCP > upperBox+1e-12);

        if tcpWorkspaceViolation

            failureReason = "tcp_outside_workspace";

        end

    end

end

%% 11. Commit or reject proposed robot state

safetyFailure = failureReason ~= "none";

if safetyFailure

    % Reject the unsafe configuration.
    % Retain the last safe robot state.

    qNext = qCurrent;
    tcpNext = tcpCurrent;

    appliedAction = zeros(7,1);

else

    qNext = candidateQ;
    tcpNext = candidateTCP;

    appliedAction = clippedAction;

end

%% 12. Calculate tracking error

trackingError = targetNext-tcpNext;

trackingDistance = norm(trackingError);

%% 13. Update final-five-second history flag

h = logical(LoggedSignals.finalWindowViolation);

firstFinalStep = cfg.maxSteps-cfg.finalAssessmentSteps;

if ~safetyFailure && nextStep >= firstFinalStep

    if trackingDistance > cfg.posTol

        h = true;

    end

end

% Once true, h remains true until the episode ends.

%% 14. Calculate ordinary reward

taskSuccess = false;

finalWindowMaxError = NaN;
finalWindowMeanError = NaN;
finalWindowSampleCount = 0;

if safetyFailure

    % Hard failure overrides every other reward.

    reward = cfg.reward.safetyFailurePenalty;

else

    % Tracking reward

    rTracking = cfg.reward.trackingWeight * ...
        exp(-(trackingDistance/cfg.posTol)^2);

    % Tolerance bonus

    rTolerance = cfg.reward.toleranceBonus * ...
        double(trackingDistance <= cfg.posTol);

    % Movement penalty uses executed increments.

    rMovement = -cfg.reward.actionWeight * ...
        mean((appliedAction/cfg.maxIncrement).^2);

    reward = rTracking+rTolerance+rMovement;

end

%% 15. Apply terminal outcome at step 400

isDone = safetyFailure;

if ~safetyFailure && nextStep == cfg.maxSteps

    % History rows 301:400 correspond to k=300:399.
    % Add the current sample k=400.
    % Total: 101 samples.

    firstHistoryIndex = ...
        cfg.maxSteps-cfg.finalAssessmentSteps+1;

    finalErrors = [ ...
        LoggedSignals.trackingDistanceHistory( ...
        firstHistoryIndex:cfg.maxSteps); ...
        trackingDistance];

    assert(numel(finalErrors)== ...
        cfg.finalAssessmentSteps+1);

    finalWindowMaxError = max(finalErrors);
    finalWindowMeanError = mean(finalErrors);

    finalWindowSampleCount = numel(finalErrors);

    taskSuccess = ~h;

    if taskSuccess

        reward = reward + ...
            cfg.reward.terminalSuccessBonus;

        failureReason = "none";

    else

        reward = reward + ...
            cfg.reward.terminalTrackingFailurePenalty;

        failureReason = "tracking_failure";

    end

    isDone = cfg.termination.onMaxSteps;

end

%% 16. Initialize additional diagnostic histories

LoggedSignals = initializeStepDiagnostics( ...
    LoggedSignals,cfg,tcpCurrent);

%% 17. Update episode state

LoggedSignals.q = qNext;

LoggedSignals.targetPosition = targetNext;

LoggedSignals.stepCount = nextStep;

LoggedSignals.finalWindowViolation = h;

LoggedSignals.episodeReturn = ...
    LoggedSignals.episodeReturn+reward;

LoggedSignals.isDone = isDone;

LoggedSignals.failureReason = failureReason;

LoggedSignals.safetyFailure = safetyFailure;

LoggedSignals.taskSuccess = taskSuccess;

LoggedSignals.finalWindowMaxError = ...
    finalWindowMaxError;

LoggedSignals.finalWindowMeanError = ...
    finalWindowMeanError;

LoggedSignals.finalWindowSampleCount = ...
    finalWindowSampleCount;

%% 18. Save transition histories

actionIndex = nextStep;
stateIndex = nextStep+1;

LoggedSignals.rawActionHistory(actionIndex,:) = ...
    rawAction';

LoggedSignals.appliedActionHistory(actionIndex,:) = ...
    appliedAction';

LoggedSignals.clippedActionHistory(actionIndex,:) = ...
    clippedAction';

LoggedSignals.actionClippedHistory(actionIndex) = ...
    actionWasClipped;

LoggedSignals.candidateQHistory(actionIndex,:) = ...
    candidateQ';

LoggedSignals.candidateTCPHistory(actionIndex,:) = ...
    candidateTCP';

LoggedSignals.safetyReasonHistory(actionIndex) = ...
    failureReason;

LoggedSignals.safetyFailureHistory(actionIndex) = ...
    safetyFailure;

LoggedSignals.jointLimitViolationHistory(actionIndex) = ...
    jointLimitViolation;

LoggedSignals.selfCollisionHistory(actionIndex) = ...
    selfCollision;

LoggedSignals.tcpWorkspaceViolationHistory(actionIndex) = ...
    tcpWorkspaceViolation;

LoggedSignals.invalidNumericHistory(actionIndex) = ...
    invalidNumericState;

LoggedSignals.collisionPairHistory{actionIndex} = ...
    collisionPairs;

LoggedSignals.doneHistory(actionIndex) = isDone;

LoggedSignals.rewardHistory(actionIndex) = reward;

LoggedSignals.qHistory(stateIndex,:) = qNext';

LoggedSignals.targetHistory(stateIndex,:) = targetNext';

LoggedSignals.trackingErrorHistory(stateIndex,:) = ...
    trackingError';

LoggedSignals.trackingDistanceHistory(stateIndex) = ...
    trackingDistance;

LoggedSignals.tcpHistory(stateIndex,:) = tcpNext';

LoggedSignals.finalWindowViolationHistory(stateIndex) = h;

%% 19. Construct next observation

nextState.q = qNext;

nextState.targetPosition = targetNext;

nextState.targetVelocity = targetVelocity;

nextState.stepCount = nextStep;

nextState.finalWindowViolation = h;

nextObservation = buildPandaObservation( ...
    robot,cfg,nextState);

assert(numel(nextObservation)==cfg.observation.dimension);
assert(all(isfinite(nextObservation)));

%% 20. Save last-step diagnostic information

LoggedSignals.lastStepInfo = struct( ...
    "rawAction",rawAction, ...
    "clippedAction",clippedAction, ...
    "appliedAction",appliedAction, ...
    "actionWasClipped",actionWasClipped, ...
    "proposedQ",candidateQ, ...
    "proposedTCP",candidateTCP, ...
    "jointLimitViolation",jointLimitViolation, ...
    "selfCollision",selfCollision, ...
    "tcpWorkspaceViolation",tcpWorkspaceViolation, ...
    "invalidNumericState",invalidNumericState, ...
    "trackingDistance",trackingDistance, ...
    "reward",reward, ...
    "failureReason",failureReason, ...
    "safetyFailure",safetyFailure, ...
    "taskSuccess",taskSuccess);

end


%% LOCAL FUNCTION: Initialize diagnostic histories

function L = initializeStepDiagnostics(L,cfg,tcpInitial)

N = cfg.maxSteps;

if ~isfield(L,"tcpHistory")

    L.tcpHistory = nan(N+1,3);
    L.tcpHistory(1,:) = tcpInitial';

end

if ~isfield(L,"clippedActionHistory")
    L.clippedActionHistory = nan(N,7);
end

if ~isfield(L,"actionClippedHistory")
    L.actionClippedHistory = false(N,1);
end

if ~isfield(L,"candidateQHistory")
    L.candidateQHistory = nan(N,7);
end

if ~isfield(L,"candidateTCPHistory")
    L.candidateTCPHistory = nan(N,3);
end

if ~isfield(L,"safetyReasonHistory")
    L.safetyReasonHistory = ...
        repmat("not_evaluated",N,1);
end

if ~isfield(L,"safetyFailureHistory")
    L.safetyFailureHistory = false(N,1);
end

if ~isfield(L,"jointLimitViolationHistory")
    L.jointLimitViolationHistory = false(N,1);
end

if ~isfield(L,"selfCollisionHistory")
    L.selfCollisionHistory = false(N,1);
end

if ~isfield(L,"tcpWorkspaceViolationHistory")
    L.tcpWorkspaceViolationHistory = false(N,1);
end

if ~isfield(L,"invalidNumericHistory")
    L.invalidNumericHistory = false(N,1);
end

if ~isfield(L,"collisionPairHistory")
    L.collisionPairHistory = cell(N,1);
end

if ~isfield(L,"doneHistory")
    L.doneHistory = false(N,1);
end

if ~isfield(L,"finalWindowViolationHistory")

    L.finalWindowViolationHistory = false(N+1,1);

    L.finalWindowViolationHistory(1) = ...
        logical(L.finalWindowViolation);

end

end
