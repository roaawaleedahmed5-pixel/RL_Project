
%% STEP 02C.2 - POSITIVE ACTION CLIPPING VALIDATION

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

%% 2. Load robot and configuration

cfg = frankaTrackingConfig();

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

robotTCP = copy(robot);

handBody = getBody(robotTCP,"panda_link8");

addFrame(handBody,"panda_tcp", ...
    "panda_link8",cfg.T_F_TCP);

skipPairs = pandaCollisionSkipPairs(robot);

%% 3. Nominal reset

[obs0,L0] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

q0 = L0.q;

lower = cfg.action.lower(:);
upper = cfg.action.upper(:);

assert(all(upper>0), ...
    "Upper action limits must be positive.");

%% 4. Search for the largest safe positive action

patterns = dec2bin(1:127,7)-'0';

[~,order] = sort(sum(patterns,2),"descend");

patterns = patterns(order,:);

actionFound = false;

qGripper = cfg.fingerPositionEach*ones(2,1);

for k = 1:size(patterns,1)

    selected = logical(patterns(k,:)');

    rawAction = zeros(7,1);

    rawAction(selected) = 2*upper(selected);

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
        robot,candidateQ,cfg.T_F_TCP,qGripper);

    candidateTCP = T(1:3,4);

    workspacePass = all( ...
        candidateTCP >= cfg.box(:,1)-1e-12 & ...
        candidateTCP <= cfg.box(:,2)+1e-12);

    if ~workspacePass
        continue;
    end

    % Self-collision

    [~,collisionFlags] = listSelfCollisionPairs( ...
        robot,[candidateQ;qGripper],skipPairs);

    if any(collisionFlags(:))
        continue;
    end

    actionFound = true;
    break;

end

assert(actionFound, ...
    "No safe positive clipping configuration was found.");

%% 5. Execute positive action

fprintf("\nSelected positive joints: ");
disp(find(selected)');

fprintf("Raw action:\n");
disp(rawAction');

fprintf("Expected clipped action:\n");
disp(expectedClipped');

[obs1,reward,isDone,L1] = stepPandaTrackingEnv( ...
    rawAction,L0,robot,cfg,skipPairs);

%% 6. Validate clipping

actualClipped = L1.clippedActionHistory(1,:)';

actualApplied = L1.appliedActionHistory(1,:)';

actualJointChange = L1.q-q0;

assert(L1.actionClippedHistory(1), ...
    "FAIL: Positive clipping was not detected.");

assert(norm(actualClipped-expectedClipped)<1e-12, ...
    "FAIL: Incorrect clipped action.");

assert(norm(actualApplied-expectedClipped)<1e-12, ...
    "FAIL: Incorrect applied action.");

assert(norm(actualJointChange-expectedClipped)<1e-10, ...
    "FAIL: Joint displacement mismatch.");

assert(all(actualApplied(selected)>0), ...
    "FAIL: Positive increments were not applied.");

assert(all(abs(actualApplied(selected)-upper(selected))<1e-12), ...
    "FAIL: Upper action limits were not respected.");

assert(~isDone && ~L1.safetyFailure, ...
    "FAIL: Unexpected safety termination.");

%% 7. Validate target advancement

expectedTarget = L0.targetPosition + ...
    cfg.dt*L0.targetVelocity;

assert(norm(L1.targetPosition-expectedTarget)<1e-10, ...
    "FAIL: Target advancement incorrect.");

%% 8. Independently validate reward

d = L1.trackingDistanceHistory(2);

rTracking = cfg.reward.trackingWeight* ...
    exp(-(d/cfg.observation.errorScale)^2);

rTolerance = cfg.reward.toleranceBonus* ...
    double(d<=cfg.posTol);

rMovement = -cfg.reward.actionWeight/7* ...
    sum((actualApplied/cfg.maxIncrement).^2);

expectedReward = rTracking+rTolerance+rMovement;

assert(abs(reward-expectedReward)<1e-10, ...
    "FAIL: Reward mismatch.");

%% 9. Display results

fprintf("\n====================================\n");
fprintf("STEP 02C.2 - POSITIVE CLIPPING\n");
fprintf("====================================\n");

fprintf("Positive joints clipped: %d / 7\n",nnz(selected));

fprintf("Maximum applied increment: %.5f rad\n", ...
    max(actualApplied));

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

fprintf("\nPASS: Positive action clipping validated.\n");

%% 10. Save evidence

save(fullfile(resultsDir, ...
    "P02C2_Positive_Clipping.mat"), ...
    "cfg","obs0","obs1","L0","L1", ...
    "rawAction","expectedClipped", ...
    "selected","expectedReward","reward");

fprintf("\nEvidence saved successfully.\n");
