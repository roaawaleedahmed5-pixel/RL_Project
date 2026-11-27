
function [initialObservation, LoggedSignals] = ...
    resetPandaTrackingEnv(robot, robotTCP, cfg, ...
    resetMode, randomStream, skipPairs)
%RESETPANDATRACKINGENV Initialize a new tracking episode.
%
% Modes:
%   "nominal" - use the exact validated qReady configuration.
%   "sampled" - rejection-sample a valid configuration.
%
% Sampled mode requires a RandStream object.
%
% The function initializes all episode variables and returns
% the initial 15-dimensional observation.

%% 1. Handle optional inputs

if nargin < 4 || isempty(resetMode)
    resetMode = "sampled";
end

if nargin < 5
    randomStream = [];
end

if nargin < 6 || isempty(skipPairs)
    skipPairs = pandaCollisionSkipPairs(robot);
end

resetMode = lower(string(resetMode));

assert(isscalar(resetMode) && ...
    any(resetMode == ["nominal","sampled"]), ...
    "Reset mode must be nominal or sampled.");

%% 2. Initialize rejection counters

rejectionCounts = struct( ...
    "invalid_numeric", 0, ...
    "invalid_direction", 0, ...
    "target_speed_range", 0, ...
    "target_direction", 0, ...
    "joint_limits", 0, ...
    "self_collision", 0, ...
    "tcp_outside_workspace", 0, ...
    "dexterity", 0, ...
    "target_line_outside_workspace", 0, ...
    "other", 0);

accepted = false;
attemptCount = 0;

%% 3. Generate and validate the reset candidate

switch resetMode

    case "nominal"

        % Deterministic initial configuration
        qCandidate = cfg.reset.nominal.q(:);

        targetSpeed = cfg.reset.nominal.speed;

        targetDirection = ...
            cfg.reset.nominal.direction(:);

        attemptCount = 1;

        validation = validateResetCandidate( ...
            robot, robotTCP, qCandidate, ...
            targetSpeed, targetDirection, ...
            cfg, skipPairs);

        accepted = validation.Valid;

        if ~accepted
            error("PandaReset:InvalidNominal", ...
                "Nominal reset rejected: %s", ...
                validation.Reason);
        end

    case "sampled"

        % A shared stream must be passed to preserve
        % reproducibility across successive episodes.

        assert(isa(randomStream,"RandStream"), ...
            ["Sampled reset requires a RandStream. " ...
             "Create one using cfg.reset.sampleSeed."]);

        qCenter = cfg.reset.nominal.q(:);

        halfRange = cfg.reset.full.armHalfRange(:);

        speedRange = cfg.reset.full.speedRange(:);

        targetDirection = ...
            cfg.reset.full.direction(:);

        maxAttempts = ...
            cfg.reset.full.maxSamplingAttempts;

        assert(numel(qCenter) == 7);
        assert(numel(halfRange) == 7);
        assert(numel(speedRange) == 2);
        assert(all(halfRange >= 0));
        assert(speedRange(1) > 0 && ...
               speedRange(2) >= speedRange(1));

        for attempt = 1:maxAttempts

            attemptCount = attempt;

            %% Generate candidate joint configuration

            randomOffset = ...
                (2*rand(randomStream,7,1)-1).*halfRange;

            qCandidate = qCenter + randomOffset;

            %% Generate target speed

            targetSpeed = speedRange(1) + ...
                rand(randomStream)* ...
                (speedRange(2)-speedRange(1));

            %% Validate candidate

            validation = validateResetCandidate( ...
                robot, robotTCP, qCandidate, ...
                targetSpeed, targetDirection, ...
                cfg, skipPairs);

            if validation.Valid
                accepted = true;
                break;
            end

            %% Record rejection reason

            reasonField = char(validation.Reason);

            if isfield(rejectionCounts,reasonField)
                rejectionCounts.(reasonField) = ...
                    rejectionCounts.(reasonField)+1;
            else
                rejectionCounts.other = ...
                    rejectionCounts.other+1;
            end

        end

        if ~accepted
            error("PandaReset:SamplingFailed", ...
                ["No valid reset found after %d attempts. " ...
                 "Inspect the rejection counts and sampling region."], ...
                 maxAttempts);
        end

end

%% 4. Initialize the accepted robot and target state

qArm = qCandidate(:);

targetPosition = validation.TCPPosition(:);

targetVelocity = targetSpeed*targetDirection;

%% 5. Initialize the observation state

state = struct();

state.q = qArm;

state.targetPosition = targetPosition;

state.targetVelocity = targetVelocity;

state.stepCount = 0;

state.finalWindowViolation = false;

[initialObservation, observationInfo] = ...
    buildPandaObservation(robot,cfg,state);

%% 6. Verify initial conditions

assert(numel(initialObservation) == 15, ...
    "Initial observation must have 15 elements.");

assert(all(isfinite(initialObservation)), ...
    "Initial observation contains nonfinite values.");

assert(observationInfo.trackingDistance < 1e-9, ...
    "Initial TCP tracking error must be zero.");

assert(state.stepCount == 0);

assert(~state.finalWindowViolation);

%% 7. Initialize LoggedSignals

LoggedSignals = struct();

% Current task state
LoggedSignals.q = qArm;

LoggedSignals.targetPosition = targetPosition;

LoggedSignals.targetVelocity = targetVelocity;

LoggedSignals.targetSpeed = targetSpeed;

LoggedSignals.targetDirection = targetDirection;

LoggedSignals.stepCount = 0;

% Episode history
LoggedSignals.finalWindowViolation = false;

LoggedSignals.episodeReturn = 0;

LoggedSignals.failureReason = "none";

LoggedSignals.isDone = false;

% Initial conditions
LoggedSignals.initialTCPPosition = ...
    validation.TCPPosition;

LoggedSignals.initialTrackingError = ...
    observationInfo.trackingError;

LoggedSignals.initialObservation = initialObservation;

% History buffers: row 1 is the initial state
LoggedSignals.qHistory = ...
    nan(cfg.maxSteps+1,7);

LoggedSignals.targetHistory = ...
    nan(cfg.maxSteps+1,3);

LoggedSignals.trackingErrorHistory = ...
    nan(cfg.maxSteps+1,3);

LoggedSignals.trackingDistanceHistory = ...
    nan(cfg.maxSteps+1,1);

LoggedSignals.qHistory(1,:) = qArm';

LoggedSignals.targetHistory(1,:) = targetPosition';

LoggedSignals.trackingErrorHistory(1,:) = ...
    observationInfo.trackingError';

LoggedSignals.trackingDistanceHistory(1) = ...
    observationInfo.trackingDistance;

% Transition logs: one row per action
LoggedSignals.rewardHistory = ...
    nan(cfg.maxSteps,1);

LoggedSignals.rawActionHistory = ...
    nan(cfg.maxSteps,7);

LoggedSignals.appliedActionHistory = ...
    nan(cfg.maxSteps,7);

% Reset diagnostics
LoggedSignals.resetMode = resetMode;

LoggedSignals.resetAttemptCount = attemptCount;

LoggedSignals.resetRejectionCounts = rejectionCounts;

LoggedSignals.resetValidation = validation;

LoggedSignals.resetSeed = cfg.reset.sampleSeed;

%% 8. Display reset summary

fprintf("\n===== PANDA EPISODE RESET =====\n");

fprintf("Reset mode: %s\n",resetMode);

fprintf("Accepted configuration after %d attempt(s).\n", ...
    attemptCount);

fprintf("Target speed: %.5f m/s\n",targetSpeed);

fprintf("TCP position: [%.5f %.5f %.5f] m\n", ...
    targetPosition);

fprintf("Minimum singular value: %.5f\n", ...
    validation.SigmaMin);

fprintf("Condition number: %.5f\n", ...
    validation.ConditionNumber);

fprintf("Initial tracking error: %.3e m\n", ...
    observationInfo.trackingDistance);

fprintf("Observation dimension: %d\n", ...
    numel(initialObservation));

fprintf("Episode state initialized successfully.\n");

end
