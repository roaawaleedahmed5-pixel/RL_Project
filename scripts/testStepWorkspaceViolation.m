
%% STEP 02C.5 - TCP WORKSPACE TERMINATION TEST

clear;
clc;

%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

addpath(fullfile(projectRoot,"config"));
addpath(genpath(fullfile(projectRoot,"src")));

cfg = frankaTrackingConfig();

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

robotTCP = copy(robot);

flangeBody = getBody(robotTCP,"panda_link8");

addFrame(flangeBody,"panda_tcp", ...
    "panda_link8",cfg.T_F_TCP);

skipPairs = pandaCollisionSkipPairs(robot);

qGripper = cfg.fingerPositionEach*ones(2,1);

lower = cfg.jointLimits.lower(:);
upper = cfg.jointLimits.upper(:);

box = cfg.box;

xMin = box(1,1);

inc = cfg.maxIncrement;

resultsDir = fullfile(projectRoot, ...
    "results","progress2","validation");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

%% 2. Generate possible safe reset configurations

rng(46405,"twister");

qReady = cfg.reset.nominal.q(:);

halfRange = cfg.reset.full.armHalfRange(:);

maxSamples = 20000;

% All 128 corners of the seven-dimensional action cube.
cornerPatterns = 2*(dec2bin(0:127,7)-'0')-1;

% Also include single-joint actions.
singleActions = zeros(14,7);

for j = 1:7
    singleActions(2*j-1,j) = 1;
    singleActions(2*j,j) = -1;
end

found = false;

testedStarts = 0;
testedActions = 0;
collisionRejected = 0;
resetRejected = 0;

lastResetReason = "none";

fprintf("\nSearching for a valid workspace-boundary test...\n");

for k = 1:maxSamples

    %% Generate a candidate safe reset

    if k == 1
        qSafeTry = qReady;
    else
        qSafeTry = qReady + ...
            (2*rand(7,1)-1).*halfRange;
    end

    if any(qSafeTry < lower | qSafeTry > upper)
        continue;
    end

    [TSafe,~,~] = forwardKinematicsTCP( ...
        robot,qSafeTry,cfg.T_F_TCP,qGripper);

    pSafeTry = TSafe(1:3,4);

    if ~all(isfinite(TSafe(:))) || ...
            ~isInsideBox(pSafeTry,box)

        continue;
    end

    % We specifically approach the lower X boundary.
    if pSafeTry(1) > xMin+0.04
        continue;
    end

    % The complete nominal target line must remain valid.
    pEnd = pSafeTry + ...
        cfg.duration*cfg.reset.nominal.speed* ...
        cfg.reset.nominal.direction(:);

    if ~isInsideBox(pEnd,box)
        continue;
    end

    % Safe reset must also be collision-free.
    [~,safeFlags] = listSelfCollisionPairs( ...
        robot,[qSafeTry;qGripper],skipPairs);

    if any(safeFlags(:))
        continue;
    end

    testedStarts = testedStarts+1;

    %% 3. Estimate TCP X sensitivity

    epsilon = 1e-5;

    gradX = zeros(7,1);

    for j = 1:7

        qPlus = qSafeTry;
        qMinus = qSafeTry;

        qPlus(j) = qPlus(j)+epsilon;
        qMinus(j) = qMinus(j)-epsilon;

        TPlus = forwardKinematicsTCP( ...
            robot,qPlus,cfg.T_F_TCP,qGripper);

        TMinus = forwardKinematicsTCP( ...
            robot,qMinus,cfg.T_F_TCP,qGripper);

        gradX(j) = ...
            (TPlus(1,4)-TMinus(1,4))/(2*epsilon);

    end

    %% 4. Generate actions that move TCP toward lower X

    gradientPatterns = [-sign(gradX)'; sign(gradX)'];

    actionPatterns = [ ...
        cornerPatterns;
        singleActions;
        gradientPatterns];

    scales = [1 0.75 0.50];

    for scale = scales

        predictedDx = scale*inc* ...
            (actionPatterns*gradX);

        [~,order] = sort(predictedDx,"ascend");

        for jj = order(:)'

            % No later action has a better predicted
            % displacement toward the lower boundary.
            if pSafeTry(1)+predictedDx(jj) >= xMin-1e-7
                break;
            end

            action = scale*inc*actionPatterns(jj,:)';

            qCandidate = qSafeTry+action;

            testedActions = testedActions+1;

            %% Joint-limit validation

            if any(qCandidate < lower-1e-12 | ...
                   qCandidate > upper+1e-12)

                continue;
            end

            %% Candidate TCP

            [TCandidate,~,~] = forwardKinematicsTCP( ...
                robot,qCandidate,cfg.T_F_TCP,qGripper);

            pCandidate = TCandidate(1:3,4);

            if ~all(isfinite(TCandidate(:)))
                continue;
            end

            % Require an X-only workspace violation.
            xViolation = pCandidate(1)<xMin-1e-7;

            yzInside = all( ...
                pCandidate(2:3)>=box(2:3,1)+1e-9 & ...
                pCandidate(2:3)<=box(2:3,2)-1e-9);

            if ~xViolation || ~yzInside
                continue;
            end

            %% Self-collision validation

            [~,candidateFlags] = listSelfCollisionPairs( ...
                robot,[qCandidate;qGripper],skipPairs);

            if any(candidateFlags(:))

                collisionRejected = collisionRejected+1;
                continue;

            end

            %% Validate safe configuration as an actual reset

            validation = validateResetCandidate( ...
                robot,robotTCP,qSafeTry, ...
                cfg.reset.nominal.speed, ...
                cfg.reset.nominal.direction, ...
                cfg,skipPairs);

            if ~validation.Valid

                resetRejected = resetRejected+1;
                lastResetReason = string(validation.Reason);

                continue;

            end

            % Found a valid safe-to-unsafe transition.
            found = true;

            qSafe = qSafeTry;
            pSafe = pSafeTry;

            qOutside = qCandidate;
            pOutside = pCandidate;

            workspaceAction = action;

            safeValidation = validation;

            break;

        end

        if found
            break;
        end

    end

    if found
        break;
    end

    if mod(k,2000)==0
        fprintf("Reset candidates examined: %d / %d\n", ...
            k,maxSamples);
    end

end

%% 5. Search result

searchInfo = struct( ...
    "Found",found, ...
    "Samples",k, ...
    "SafeStarts",testedStarts, ...
    "ActionsTested",testedActions, ...
    "CollisionRejected",collisionRejected, ...
    "ResetRejected",resetRejected, ...
    "LastResetReason",lastResetReason);

if ~found

    save(fullfile(resultsDir, ...
        "P02C5_Workspace_Search.mat"), ...
        "searchInfo");

    error("No valid workspace-boundary transition found.");

end

fprintf("\nValid transition found!\n");

fprintf("Safe TCP X: %.8f m\n",pSafe(1));

fprintf("Candidate TCP X: %.8f m\n",pOutside(1));

fprintf("Workspace minimum X: %.8f m\n",xMin);

fprintf("Maximum joint increment: %.8f rad\n", ...
    max(abs(workspaceAction)));

%% 6. Initialize environment at the validated safe reset

cfgTest = cfg;

cfgTest.reset.nominal.q = qSafe;

[obs0,L0] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfgTest,"nominal",[],skipPairs);

assert(norm(L0.q-qSafe,inf)<1e-10);

assert(L0.resetValidation.Valid);

%% 7. Recheck the proposed transition

qCheck = L0.q+workspaceAction;

assert(norm(qCheck-qOutside,inf)<1e-10);

assert(max(abs(workspaceAction))<=inc+1e-12);

assert(all(qCheck>=lower-1e-12 & ...
           qCheck<=upper+1e-12));

[TCheck,~,~] = forwardKinematicsTCP( ...
    robot,qCheck,cfgTest.T_F_TCP,qGripper);

pCheck = TCheck(1:3,4);

assert(norm(pCheck-pOutside)<1e-10);

assert(pCheck(1)<xMin-1e-7);

assert(all(pCheck(2:3)>=box(2:3,1)+1e-9 & ...
           pCheck(2:3)<=box(2:3,2)-1e-9));

[~,finalCollisionFlags] = listSelfCollisionPairs( ...
    robot,[qCheck;qGripper],skipPairs);

assert(~any(finalCollisionFlags(:)));

%% 8. Execute the actual environment step

[obs1,reward,isDone,L1] = stepPandaTrackingEnv( ...
    workspaceAction,L0,robot,cfgTest,skipPairs);

%% 9. Validate workspace termination

assert(isDone);
assert(L1.isDone);
assert(L1.safetyFailure);

assert(L1.failureReason=="tcp_outside_workspace");

assert(L1.lastStepInfo.tcpWorkspaceViolation);

assert(~L1.lastStepInfo.jointLimitViolation);

assert(~L1.lastStepInfo.selfCollision);

assert(~L1.lastStepInfo.invalidNumericState);

assert(~L1.lastStepInfo.actionWasClipped);

assert(abs(reward-cfg.reward.safetyFailurePenalty)<1e-12);

%% 10. Verify rollback and diagnostics

assert(norm(L1.q-qSafe,inf)<1e-12);

assert(norm(L1.lastStepInfo.proposedQ-qOutside,inf)<1e-10);

assert(norm(L1.lastStepInfo.proposedTCP-pOutside)<1e-10);

assert(all(L1.lastStepInfo.appliedAction==0));

assert(L1.tcpWorkspaceViolationHistory(1));

assert(~L1.jointLimitViolationHistory(1));

assert(~L1.selfCollisionHistory(1));

assert(~L1.invalidNumericHistory(1));

assert(L1.safetyFailureHistory(1));

assert(L1.doneHistory(1));

assert(L1.safetyReasonHistory(1)=="tcp_outside_workspace");

assert(norm(L1.qHistory(2,:)'-qSafe,inf)<1e-12);

assert(all(L1.appliedActionHistory(1,:)==0));

%% 11. Display results

fprintf("\n====================================\n");
fprintf("STEP 02C.5 - TCP WORKSPACE TEST\n");
fprintf("====================================\n");

fprintf("Safe TCP: [%.6f %.6f %.6f] m\n",pSafe);

fprintf("Proposed TCP: [%.6f %.6f %.6f] m\n",pOutside);

fprintf("Workspace X minimum: %.6f m\n",xMin);

fprintf("Maximum action increment: %.8f rad\n", ...
    max(abs(workspaceAction)));

fprintf("Joint-limit violation: %d\n", ...
    L1.lastStepInfo.jointLimitViolation);

fprintf("Self-collision: %d\n", ...
    L1.lastStepInfo.selfCollision);

fprintf("TCP workspace violation: %d\n", ...
    L1.lastStepInfo.tcpWorkspaceViolation);

fprintf("Action clipped: %d\n", ...
    L1.lastStepInfo.actionWasClipped);

fprintf("Safe configuration preserved: %d\n", ...
    norm(L1.q-qSafe,inf)<1e-12);

fprintf("Applied action after failure: ");
disp(L1.lastStepInfo.appliedAction');

fprintf("Failure reason: %s\n",L1.failureReason);

fprintf("Reward: %.6f\n",reward);

fprintf("Episode terminated: %d\n",isDone);

%% 12. Save evidence

save(fullfile(resultsDir, ...
    "P02C5_TCPWorkspace_Termination.mat"), ...
    "cfgTest","searchInfo","safeValidation", ...
    "qSafe","qOutside","pSafe","pOutside", ...
    "workspaceAction","obs0","obs1","L0","L1", ...
    "reward","isDone","-v7.3");

fprintf("\nEvidence saved successfully.\n");

fprintf("====================================\n");
fprintf("STEP 02C.5 - WORKSPACE TEST PASSED\n");
fprintf("====================================\n");


%% Local helper

function inside = isInsideBox(p,box)

    p = p(:);

    inside = all(p>=box(:,1)-1e-10 & ...
                 p<=box(:,2)+1e-10);

end
