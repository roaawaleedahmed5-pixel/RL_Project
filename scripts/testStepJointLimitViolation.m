
%% STEP 02C.3 - JOINT LIMIT TERMINATION TEST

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

% Create the separate robot model containing the TCP frame
robotTCP = copy(robot);

flangeBody = getBody(robotTCP,"panda_link8");

addFrame(flangeBody, ...
    "panda_tcp", ...
    "panda_link8", ...
    cfg.T_F_TCP);

% Verify TCP frame exists
assert(any(strcmp(robotTCP.FrameNames,"panda_tcp")), ...
    "TCP frame was not added successfully.");

skipPairs = pandaCollisionSkipPairs(robot);

lower = cfg.jointLimits.lower(:);
upper = cfg.jointLimits.upper(:);

increment = cfg.maxIncrement;
qGripper = cfg.fingerPositionEach*ones(2,1);

%% 3. Nominal reset

[obs0,L0] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

q0 = L0.q;

%% 4. Find a safe path to a joint limit

% Each row: [joint number, direction, valid steps]

pathOptions = zeros(14,3);
n = 0;

for j = 1:7
    for direction = [-1 1]

        n = n+1;

        if direction > 0
            distance = upper(j)-q0(j);
        else
            distance = q0(j)-lower(j);
        end

        nValid = floor(distance/increment+1e-9);

        pathOptions(n,:) = [j direction nValid];

    end
end

% Try the closest joint limits first.

pathOptions = sortrows(pathOptions,3);

pathFound = false;

for option = 1:size(pathOptions,1)

    j = pathOptions(option,1);
    direction = pathOptions(option,2);
    nValid = pathOptions(option,3);

    pathSafe = true;

    for k = 1:nValid

        qCandidate = q0;

        qCandidate(j) = q0(j)+ ...
            direction*increment*k;

        % Joint-limit check

        if any(qCandidate < lower-1e-10 | ...
               qCandidate > upper+1e-10)

            pathSafe = false;
            break;

        end

        % TCP workspace check

        T = forwardKinematicsTCP( ...
            robot,qCandidate,cfg.T_F_TCP,qGripper);

        p = T(1:3,4);

        if any(p < cfg.box(:,1)-1e-10 | ...
               p > cfg.box(:,2)+1e-10)

            pathSafe = false;
            break;

        end

        % Collision check

        [~,collisionFlags] = listSelfCollisionPairs( ...
            robot,[qCandidate;qGripper],skipPairs);

        if any(collisionFlags(:))

            pathSafe = false;
            break;

        end

    end

    if pathSafe

        pathFound = true;
        selectedJoint = j;
        selectedDirection = direction;
        selectedSteps = nValid;

        break;

    end

end

assert(pathFound, ...
    "No collision-free path to a joint limit was found.");

fprintf("\nSelected joint: J%d\n",selectedJoint);

fprintf("Direction: %+d\n",selectedDirection);

fprintf("Valid approach steps: %d\n",selectedSteps);

fprintf("Final violating step: %d\n",selectedSteps+1);

%% 5. Execute the valid approach

L = L0;
obs = obs0;

for k = 1:selectedSteps

    action = zeros(7,1);

    action(selectedJoint) = ...
        selectedDirection*increment;

    [obsNext,reward,isDone,Lnext] = ...
        stepPandaTrackingEnv( ...
        action,L,robot,cfg,skipPairs);

    assert(~isDone, ...
        "Unexpected termination before joint-limit violation.");

    assert(~Lnext.safetyFailure, ...
        "Unexpected safety failure during valid approach.");

    expectedQ = L.q+action;

    assert(norm(Lnext.q-expectedQ)<1e-10, ...
        "Valid approach displacement mismatch.");

    L = Lnext;
    obs = obsNext;

end

qBeforeViolation = L.q;

%% 6. Execute the violating increment

rawAction = zeros(7,1);

rawAction(selectedJoint) = ...
    selectedDirection*increment;

qAttempt = qBeforeViolation+rawAction;

jointViolation = ...
    qAttempt < lower-1e-10 | ...
    qAttempt > upper+1e-10;

assert(nnz(jointViolation)==1 && ...
       jointViolation(selectedJoint), ...
       "The final action did not violate exactly one joint limit.");

[obsFinal,rewardFinal,isDoneFinal,LFinal] = ...
    stepPandaTrackingEnv( ...
    rawAction,L,robot,cfg,skipPairs);

%% 7. Validate termination

assert(isDoneFinal, ...
    "FAIL: Joint-limit violation did not terminate the episode.");

assert(LFinal.safetyFailure, ...
    "FAIL: Safety failure flag was not activated.");

assert(abs(rewardFinal+25)<1e-10, ...
    "FAIL: Incorrect hard-failure reward.");

%% 8. Display results

fprintf("\n====================================\n");
fprintf("STEP 02C.3 - JOINT LIMIT TEST\n");
fprintf("====================================\n");

fprintf("Selected joint: J%d\n",selectedJoint);

fprintf("Joint before violation: %.8f rad\n", ...
    qBeforeViolation(selectedJoint));

fprintf("Joint attempted: %.8f rad\n", ...
    qAttempt(selectedJoint));

fprintf("Joint lower limit: %.8f rad\n", ...
    lower(selectedJoint));

fprintf("Joint upper limit: %.8f rad\n", ...
    upper(selectedJoint));

fprintf("Violating joints: %d\n",nnz(jointViolation));

fprintf("Safety failure: %d\n",LFinal.safetyFailure);

fprintf("Final reward: %.6f\n",rewardFinal);

fprintf("Episode terminated: %d\n",isDoneFinal);

fprintf("\nPASS: Joint-limit termination validated.\n");

%% 9. Save evidence

save(fullfile(resultsDir, ...
    "P02C3_JointLimit_Termination.mat"), ...
    "cfg","obs0","obsFinal","L0","LFinal", ...
    "q0","qBeforeViolation","qAttempt", ...
    "rawAction","selectedJoint", ...
    "selectedDirection","selectedSteps", ...
    "rewardFinal","isDoneFinal");

fprintf("\nEvidence saved successfully.\n");
