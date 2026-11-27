
%% STEP 02C.4 - SELF-COLLISION TERMINATION TEST

clear;
clc;

%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

addpath(fullfile(projectRoot,"config"));
addpath(genpath(fullfile(projectRoot,"src")));

cfg = frankaTrackingConfig();

robot = loadrobot( ...
    "frankaEmikaPanda",DataFormat="column");

robotTCP = copy(robot);

flangeBody = getBody(robotTCP,"panda_link8");

addFrame(flangeBody, ...
    "panda_tcp", ...
    "panda_link8", ...
    cfg.T_F_TCP);

skipPairs = pandaCollisionSkipPairs(robot);

qGripper = cfg.fingerPositionEach*ones(2,1);

lower = cfg.jointLimits.lower(:);
upper = cfg.jointLimits.upper(:);

jointRange = upper-lower;

qReady = cfg.qReady(:);

resultsDir = fullfile(projectRoot,"results","progress2");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

%% 2. Validate nominal reset

[~,Lnom] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

assert(~Lnom.isDone);
assert(norm(Lnom.q-qReady,inf)<1e-12);

%% 3. Load previous collision configurations

searchFile = fullfile(resultsDir, ...
    "P02C4_SelfCollision_Search.mat");

goalQ = zeros(7,0);

if isfile(searchFile)

    S = load(searchFile,"goalQ");

    if isfield(S,"goalQ")
        goalQ = S.goalQ;
    end

end

fprintf("\nPrevious collision configurations: %d\n", ...
    size(goalQ,2));

%% 4. Search for additional collision configurations

rng(46403,"twister");

maxAdditionalSamples = 5000;
maxGoals = 40;

for k = 1:maxAdditionalSamples

    if size(goalQ,2)>=maxGoals
        break;
    end

    qSample = lower + rand(7,1).*jointRange;

    T = forwardKinematicsTCP( ...
        robot,qSample,cfg.T_F_TCP,qGripper);

    p = T(1:3,4);

    if ~all(isfinite(T(:))) || ~isInsideBox(p,cfg.box)
        continue;
    end

    [~,flags] = listSelfCollisionPairs( ...
        robot,[qSample;qGripper],skipPairs);

    if any(flags(:))

        goalQ(:,end+1) = qSample;

    end

end

fprintf("Total collision configurations: %d\n", ...
    size(goalQ,2));

if isempty(goalQ)

    warning("No collision configurations found.");
    return;

end

%% 5. Sort goals by distance from nominal reset

goalDistance = max(abs(goalQ-qReady),[],1);

[~,order] = sort(goalDistance,"ascend");

goalQ = goalQ(:,order);

%% 6. Find the first collision boundary

scanStep = 0.0095;

found = false;

workspaceBlocked = 0;
resetRejected = 0;

lastResetFailure = "none";

for g = 1:min(size(goalQ,2),maxGoals)

    qGoal = goalQ(:,g);

    nSegments = ceil( ...
        max(abs(qGoal-qReady))/scanStep);

    nSegments = max(1,nSegments);

    qPrevious = qReady;

    boundaryFound = false;
    pathValid = true;

    for j = 1:nSegments

        alpha = j/nSegments;

        qCurrent = qReady + ...
            alpha*(qGoal-qReady);

        %% Check TCP workspace

        T = forwardKinematicsTCP( ...
            robot,qCurrent,cfg.T_F_TCP,qGripper);

        p = T(1:3,4);

        if ~all(isfinite(T(:))) || ...
                ~isInsideBox(p,cfg.box)

            pathValid = false;
            workspaceBlocked = workspaceBlocked+1;

            break;

        end

        %% Check self-collision

        [pairs,flags] = listSelfCollisionPairs( ...
            robot,[qCurrent;qGripper],skipPairs);

        if any(flags(:))

            qSafe = qPrevious;

            qCollision = qCurrent;

            collisionTCP = p;

            collisionPairs = pairs;

            boundaryFound = true;

            break;

        end

        qPrevious = qCurrent;

    end

    if ~pathValid || ~boundaryFound
        continue;
    end

    %% 7. Validate the safe configuration through reset

    cfgTest = cfg;

    cfgTest.reset.nominal.q = qSafe;

    try

        [~,Ltest] = resetPandaTrackingEnv( ...
            robot,robotTCP,cfgTest, ...
            "nominal",[],skipPairs);

    catch ME

        resetRejected = resetRejected+1;

        lastResetFailure = string(ME.message);

        continue;

    end

    %% 8. Confirm one-step collision action

    collisionAction = qCollision-qSafe;

    if max(abs(collisionAction)) > ...
            cfgTest.maxIncrement+1e-12

        continue;

    end

    assert(norm(Ltest.q-qSafe,inf)<1e-10);

    assert(isInsideBox(collisionTCP,cfg.box));

    assert(all(qCollision >= lower-1e-12 & ...
               qCollision <= upper+1e-12));

    found = true;

    break;

end

%% 9. Handle unsuccessful boundary search

if ~found

    fprintf("\nNo valid collision boundary found.\n");

    fprintf("Goals checked: %d\n", ...
        min(size(goalQ,2),maxGoals));

    fprintf("Workspace-blocked paths: %d\n", ...
        workspaceBlocked);

    fprintf("Rejected reset configurations: %d\n", ...
        resetRejected);

    fprintf("Last reset rejection: %s\n", ...
        lastResetFailure);

    save(fullfile(resultsDir, ...
        "P02C4_SelfCollision_BoundarySearch.mat"), ...
        "goalQ","workspaceBlocked","resetRejected", ...
        "lastResetFailure");

    warning("PandaSelfCollision:NoBoundary", ...
        "No valid one-step collision boundary was found.");

    return;

end

%% 10. Apply collision action through actual environment

fprintf("\nValid collision boundary found!\n");

fprintf("Maximum action increment: %.8f rad\n", ...
    max(abs(collisionAction)));

fprintf("\nApplying collision action...\n");

[~,reward,isDone,L] = stepPandaTrackingEnv( ...
    collisionAction,Ltest,robot,cfgTest,skipPairs);

%% 11. Validate collision termination

assert(isDone);

assert(L.isDone);

assert(L.safetyFailure);

assert(L.failureReason=="self_collision");

assert(L.lastStepInfo.selfCollision);

assert(~L.lastStepInfo.jointLimitViolation);

assert(~L.lastStepInfo.tcpWorkspaceViolation);

assert(~L.lastStepInfo.invalidNumericState);

assert(~L.lastStepInfo.actionWasClipped);

assert(abs(reward-cfg.reward.safetyFailurePenalty)<1e-12);

%% 12. Verify rollback

assert(norm(L.q-qSafe,inf)<1e-12);

assert(norm(L.lastStepInfo.proposedQ-qCollision,inf)<1e-10);

assert(all(L.appliedActionHistory(1,:)==0));

assert(norm(L.qHistory(2,:)'-qSafe,inf)<1e-12);

%% 13. Verify diagnostic histories

assert(L.selfCollisionHistory(1));

assert(L.safetyFailureHistory(1));

assert(~L.jointLimitViolationHistory(1));

assert(~L.tcpWorkspaceViolationHistory(1));

assert(~L.invalidNumericHistory(1));

assert(L.doneHistory(1));

assert(L.safetyReasonHistory(1)=="self_collision");

collisionPairs = L.collisionPairHistory{1};

assert(height(collisionPairs)>0);

%% 14. Display results

fprintf("\n====================================\n");
fprintf("STEP 02C.4 - SELF-COLLISION TEST\n");
fprintf("====================================\n");

fprintf("Safe reset accepted: YES\n");

fprintf("Candidate TCP inside workspace: YES\n");

fprintf("Joint limits valid: YES\n");

fprintf("Action within limit: YES\n");

fprintf("Action clipped: NO\n");

fprintf("Self-collision detected: YES\n");

fprintf("Joint-limit violation: NO\n");

fprintf("TCP workspace violation: NO\n");

fprintf("Last safe configuration preserved: YES\n");

fprintf("Applied action after failure: ZERO\n");

fprintf("Reward: %.6f\n",reward);

fprintf("Failure reason: %s\n",L.failureReason);

fprintf("Episode terminated: %d\n",isDone);

fprintf("\nDetected collision pairs:\n");

disp(collisionPairs);

%% 15. Save evidence

searchInfo = struct( ...
    "Found",true, ...
    "MaximumAction",max(abs(collisionAction)), ...
    "WorkspaceBlockedPaths",workspaceBlocked, ...
    "RejectedResets",resetRejected);

save(fullfile(resultsDir, ...
    "P02C4_SelfCollision_Test.mat"), ...
    "cfgTest","searchInfo","qSafe","qCollision", ...
    "collisionTCP","collisionAction","collisionPairs", ...
    "reward","isDone","L","-v7.3");

fprintf("\nEvidence saved successfully.\n");

fprintf("====================================\n");
fprintf("STEP 02C.4 - SELF-COLLISION TEST PASSED\n");
fprintf("====================================\n");


%% Local helper

function inside = isInsideBox(p,box)

    p = p(:);

    inside = all(p >= box(:,1)-1e-12 & ...
                 p <= box(:,2)+1e-12);

end
