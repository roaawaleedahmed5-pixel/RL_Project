
%% STEP 02C.2 - ACTION CLIPPING VALIDATION

clear; clc; close all;

%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

addpath(genpath(fullfile(projectRoot,"src")));
addpath(fullfile(projectRoot,"config"));

resultsDir = fullfile(projectRoot, ...
    "results","progress2","validation");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

fprintf("Project root: %s\n",projectRoot);

%% 2. Load robot and configuration

cfg = frankaTrackingConfig();

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

robotTCP = copy(robot);

handBody = getBody(robotTCP,"panda_link8");

addFrame(handBody,"panda_tcp", ...
    "panda_link8",cfg.T_F_TCP);

skipPairs = pandaCollisionSkipPairs(robot);

%% 3. Generate nominal episode

[obs0,L0] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

q0 = L0.q;
target0 = L0.targetPosition;

lower = cfg.action.lower(:);
upper = cfg.action.upper(:);

%% 4. Find a safe action that exceeds all 7 bounds

% Search the 128 possible combinations of saturated
% positive and negative joint increments.

patterns = dec2bin(0:127,7)-'0';
patterns = 2*patterns-1;

actionFound = false;

for k = 1:size(patterns,1)

    signs = patterns(k,:)';

    rawAction = zeros(7,1);

    for j = 1:7

        if signs(j)>0
            rawAction(j) = 2*upper(j);
        else
            rawAction(j) = 2*lower(j);
        end

    end

    expectedClipped = min(max(rawAction,lower),upper);

    candidateQ = q0+expectedClipped;

    % Joint limits

    limitsPass = all( ...
        candidateQ >= cfg.jointLimits.lower-1e-12 & ...
        candidateQ <= cfg.jointLimits.upper+1e-12);

    if ~limitsPass
        continue;
    end

    % TCP workspace

    T = forwardKinematicsTCP( ...
        robot,candidateQ,cfg.T_F_TCP, ...
        cfg.fingerPositionEach*ones(2,1));

    candidateTCP = T(1:3,4);

    workspacePass = all( ...
        candidateTCP >= cfg.box(:,1)-1e-12 & ...
        candidateTCP <= cfg.box(:,2)+1e-12);

    if ~workspacePass
        continue;
    end

    % Self-collision

    [~,collisionFlags] = listSelfCollisionPairs( ...
        robot,[candidateQ; ...
        cfg.fingerPositionEach*ones(2,1)],skipPairs);

    if any(collisionFlags(:))
        continue;
    end

    actionFound = true;
    break;

end

%% 5. Fallback: find at least one safely clipped joint

if ~actionFound

    for j = 1:7

        for direction = [-1 1]

            rawAction = zeros(7,1);

            if direction > 0
                rawAction(j) = 2*upper(j);
            else
                rawAction(j) = 2*lower(j);
            end

            expectedClipped = ...
                min(max(rawAction,lower),upper);

            candidateQ = q0+expectedClipped;

            if ~all(candidateQ >= cfg.jointLimits.lower-1e-12 & ...
                    candidateQ <= cfg.jointLimits.upper+1e-12)
                continue;
            end

            T = forwardKinematicsTCP( ...
                robot,candidateQ,cfg.T_F_TCP, ...
                cfg.fingerPositionEach*ones(2,1));

            candidateTCP = T(1:3,4);

            if ~all(candidateTCP >= cfg.box(:,1)-1e-12 & ...
                    candidateTCP <= cfg.box(:,2)+1e-12)
                continue;
            end

            [~,collisionFlags] = listSelfCollisionPairs( ...
                robot,[candidateQ; ...
                cfg.fingerPositionEach*ones(2,1)],skipPairs);

            if any(collisionFlags(:))
                continue;
            end

            actionFound = true;
            break;

        end

        if actionFound
            break;
        end

    end

end

assert(actionFound, ...
    "No safe clipping test action was found.");

%% 6. Execute the action

fprintf("\nRaw action:\n");
disp(rawAction');

fprintf("Expected clipped action:\n");
disp(expectedClipped');

[obs1,reward,isDone,L1] = stepPandaTrackingEnv( ...
    rawAction,L0,robot,cfg,skipPairs);

%% 7. Validate clipping

actualApplied = L1.appliedActionHistory(1,:)';

actualClipped = L1.clippedActionHistory(1,:)';

actualJointChange = L1.q-q0;

assert(L1.actionClippedHistory(1), ...
    "FAIL: Clipping was not detected.");

assert(norm(actualClipped-expectedClipped)<1e-12, ...
    "FAIL: Incorrect clipped action.");

assert(norm(actualApplied-expectedClipped)<1e-12, ...
    "FAIL: Incorrect applied action.");

assert(norm(actualJointChange-expectedClipped)<1e-10, ...
    "FAIL: Joint displacement does not match clipped action.");

assert(~isDone, ...
    "FAIL: Safe clipping test terminated unexpectedly.");

assert(~L1.safetyFailure, ...
    "FAIL: Unexpected safety failure.");

assert(L1.stepCount==1);

%% 8. Validate target advancement

expectedTarget = target0+cfg.dt*L0.targetVelocity;

assert(norm(L1.targetPosition-expectedTarget)<1e-10, ...
    "FAIL: Target advancement incorrect.");

%% 9. Independently verify reward

d = L1.trackingDistanceHistory(2);

rTracking = cfg.reward.trackingWeight * ...
    exp(-(d/cfg.observation.errorScale)^2);

rTolerance = cfg.reward.toleranceBonus * ...
    double(d<=cfg.posTol);

rMovement = -cfg.reward.actionWeight/7 * ...
    sum((actualApplied/cfg.maxIncrement).^2);

expectedReward = rTracking+rTolerance+rMovement;

assert(abs(reward-expectedReward)<1e-10, ...
    "FAIL: Reward does not match Progress 1 formulation.");

%% 10. Display results

fprintf("\n====================================\n");
fprintf("STEP 02C.2 - ACTION CLIPPING TEST\n");
fprintf("====================================\n");

fprintf("Number of clipped joints: %d / 7\n", ...
    nnz(abs(rawAction-expectedClipped)>1e-12));

fprintf("Maximum applied increment: %.5f rad\n", ...
    max(abs(actualApplied)));

fprintf("Maximum permitted increment: %.5f rad\n", ...
    cfg.maxIncrement);

fprintf("Joint displacement error: %.3e rad\n", ...
    norm(actualJointChange-expectedClipped));

fprintf("Tracking distance: %.6f m\n",d);

fprintf("Tracking reward: %.6f\n",rTracking);
fprintf("Tolerance reward: %.6f\n",rTolerance);
fprintf("Movement penalty: %.6f\n",rMovement);

fprintf("Actual reward: %.8f\n",reward);
fprintf("Expected reward: %.8f\n",expectedReward);

fprintf("Episode terminated: %d\n",isDone);

fprintf("\nPASS: Action clipping validated.\n");

%% 11. Save evidence

save(fullfile(resultsDir, ...
    "P02C2_Action_Clipping_Test.mat"), ...
    "cfg","obs0","obs1","L0","L1", ...
    "rawAction","expectedClipped", ...
    "expectedReward","reward");

fid = fopen(fullfile(resultsDir, ...
    "P02C2_Action_Clipping_Test.txt"),"w");

fprintf(fid,"STEP 02C.2 - ACTION CLIPPING\n");
fprintf(fid,"Action clipping: PASS\n");
fprintf(fid,"Joint displacement: PASS\n");
fprintf(fid,"Target advancement: PASS\n");
fprintf(fid,"Reward formulation: PASS\n");
fprintf(fid,"Safety checks: PASS\n");
fprintf(fid,"Episode termination: PASS\n");

fprintf(fid,"Reward: %.8f\n",reward);
fprintf(fid,"Expected reward: %.8f\n",expectedReward);

fclose(fid);

fprintf("Evidence saved successfully.\n");
