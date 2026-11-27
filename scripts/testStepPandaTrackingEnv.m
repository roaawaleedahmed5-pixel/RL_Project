
%% STEP 02C.1 - ZERO ACTION SMOKE TEST

clear; clc; close all;

%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

addpath(genpath(fullfile(projectRoot,"src")));
addpath(fullfile(projectRoot,"config"));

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

%% 3. Reset environment

[obs0,L] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

q0 = L.q;
target0 = L.targetPosition;

%% 4. Execute one zero-action transition

action = zeros(7,1);

[obs1,reward,isDone,L] = stepPandaTrackingEnv( ...
    action,L,robot,cfg,skipPairs);

%% 5. Validate results

expectedTarget = target0 + cfg.dt*L.targetVelocity;

assert(norm(L.q-q0)<1e-12, ...
    "FAIL: Robot moved despite zero action.");

assert(norm(L.targetPosition-expectedTarget)<1e-10, ...
    "FAIL: Target displacement incorrect.");

assert(numel(obs1)==15, ...
    "FAIL: Observation dimension incorrect.");

assert(~isDone, ...
    "FAIL: Episode terminated unexpectedly.");

assert(~L.safetyFailure, ...
    "FAIL: Unexpected safety violation.");

assert(L.stepCount==1, ...
    "FAIL: Incorrect step counter.");

assert(all(isfinite(obs1)), ...
    "FAIL: Invalid observation.");

%% 6. Display results

fprintf("\n===== ZERO ACTION TEST =====\n");

fprintf("Initial observation dimension: %d\n",numel(obs0));
fprintf("Next observation dimension: %d\n",numel(obs1));

fprintf("Joint displacement: %.3e rad\n",norm(L.q-q0));

fprintf("Target displacement: %.6f mm\n", ...
    1000*norm(L.targetPosition-target0));

fprintf("Expected displacement: %.6f mm\n", ...
    1000*cfg.dt*norm(L.targetVelocity));

fprintf("Reward: %.6f\n",reward);

fprintf("Episode terminated: %d\n",isDone);

fprintf("\nSTEP 02C.1 PASSED\n");
