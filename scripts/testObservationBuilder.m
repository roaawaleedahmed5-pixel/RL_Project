
%% STEP 02B.1 - TEST OBSERVATION BUILDER
% Project: Franka Moving-Target Tracking RL
% MATLAB R2025b

clear; clc; close all;

%% 1. Project setup
scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(fileparts(scriptDir));

srcDir = fullfile(projectRoot, "src");
configDir = fullfile(projectRoot, "config");

if isfolder(srcDir)
    addpath(genpath(srcDir));
end

if isfolder(configDir)
    addpath(genpath(configDir));
end

resultsDir = fullfile(projectRoot, ...
    "results", "progress2", "validation");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

%% 2. Load robot and configuration
robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

cfg = frankaTrackingConfig();

%% 3. Construct nominal initial state
state.q = cfg.qReady(:);

[T,~,~] = forwardKinematicsTCP( ...
    robot, state.q, cfg.T_F_TCP);

state.targetPosition = T(1:3,4);
state.targetVelocity = cfg.target.nominalVelocity(:);

state.stepCount = 0;
state.finalWindowViolation = false;

%% 4. Test nominal observation
[obs, info] = buildPandaObservation( ...
    robot, cfg, state);

disp("=== NOMINAL OBSERVATION ===");
disp(obs);

disp("=== TCP POSITION ===");
disp(info.tcpPosition);

disp("=== TRACKING ERROR ===");
disp(info.trackingError);

assert(numel(obs) == 15);
assert(all(isfinite(obs)));
assert(norm(info.trackingError) < 1e-10);
assert(norm(obs(8:10)) < 1e-9);
assert(norm(obs(11:13) - cfg.target.direction(:)) < 1e-10);
assert(obs(14) == 0);
assert(obs(15) == 0);

%% 5. Test positive and negative tracking errors
statePositive = state;
statePositive.targetPosition(1) = ...
    state.targetPosition(1) + 0.01;

obsPositive = buildPandaObservation( ...
    robot, cfg, statePositive);

stateNegative = state;
stateNegative.targetPosition(1) = ...
    state.targetPosition(1) - 0.01;

obsNegative = buildPandaObservation( ...
    robot, cfg, stateNegative);

expectedError = 0.01/cfg.observation.errorScale;

assert(abs(obsPositive(8)-expectedError) < 1e-10);
assert(abs(obsNegative(8)+expectedError) < 1e-10);

%% 6. Test violation flag
stateFlag = state;
stateFlag.finalWindowViolation = true;

obsFlag = buildPandaObservation( ...
    robot, cfg, stateFlag);

assert(obsFlag(15) == 1);

%% 7. Save validation evidence
testPassed = true;

save(fullfile(resultsDir, ...
    "P02B1_ObservationBuilder_Test.mat"), ...
    "cfg", "state", "obs", "info", ...
    "obsPositive", "obsNegative", "obsFlag", ...
    "testPassed");

fid = fopen(fullfile(resultsDir, ...
    "P02B1_ObservationBuilder_Test.txt"), "w");

fprintf(fid, "STEP 02B.1 - OBSERVATION VALIDATION\n");
fprintf(fid, "Status: PASS\n");
fprintf(fid, "Observation dimension: %d\n", numel(obs));
fprintf(fid, "Initial tracking error: %.12f m\n", ...
    norm(info.trackingError));
fprintf(fid, "Positive X error: %.6f\n", obsPositive(8));
fprintf(fid, "Negative X error: %.6f\n", obsNegative(8));
fprintf(fid, "Violation flag test: %d\n", obsFlag(15));

fclose(fid);

disp("====================================");
disp("STEP 02B.1 - VALIDATION PASSED");
disp("All observation tests successful.");
disp("Results saved successfully.");
disp("====================================");
