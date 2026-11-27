
%% STEP 02E - RL FUNCTION ENVIRONMENT VALIDATION

clear;
clc;
close all;

%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));

projectRoot = fileparts(scriptDir);

addpath(fullfile(projectRoot,"config"));

addpath(genpath(fullfile(projectRoot,"src")));

cfg = frankaTrackingConfig();

resultsDir = fullfile(projectRoot, ...
    "results","progress2","validation","rlFunctionEnv");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

resetSeed = cfg.reset.sampleSeed;

%% 2. Construct actual RL environment

fprintf("\n");
fprintf("STEP 02E - RL ENVIRONMENT VALIDATION\n");

env = createPandaTrackingEnv( ...
    cfg,"sampled",resetSeed);

assert(isa(env,"rl.env.rlFunctionEnv"));

disp("PASS: Actual rlFunctionEnv object created.");

%% 3. Validate the environment

% rlFunctionEnv already performs automatic validation
% during construction. We repeat it explicitly for evidence.

validateEnvironment(env);

disp("PASS: MATLAB environment validation.");

%% 4. Inspect observation and action specifications

obsSpec = getObservationInfo(env);

actSpec = getActionInfo(env);

fprintf("\n===== ENVIRONMENT SPECIFICATIONS =====\n");

fprintf("Observation dimension: ");

disp(obsSpec.Dimension);

fprintf("Action dimension: ");

disp(actSpec.Dimension);

fprintf("Action lower limits:\n");

disp(actSpec.LowerLimit);

fprintf("Action upper limits:\n");

disp(actSpec.UpperLimit);

assert(isequal(obsSpec.Dimension,[15 1]));

assert(isequal(actSpec.Dimension,[7 1]));

assert(isequal(actSpec.LowerLimit,cfg.action.lower(:)));

assert(isequal(actSpec.UpperLimit,cfg.action.upper(:)));

disp("PASS: Observation and action specifications.");

%% 5. Test reset

initialObservation = reset(env);

initialInfo = env.Info;

assert(isequal(size(initialObservation),[15 1]));

assert(all(isfinite(initialObservation)));

assert(initialInfo.stepCount==0);

assert(initialInfo.episodeReturn==0);

assert(~initialInfo.isDone);

assert(~initialInfo.finalWindowViolation);

assert(initialInfo.failureReason=="none");

assert(initialInfo.resetValidation.Valid);

assert(norm(initialInfo.targetPosition - ...
    initialInfo.initialTCPPosition)<1e-9);

disp("PASS: Initial reset.");

%% 6. Test one valid transition

zeroAction = zeros(7,1);

[nextObservation,reward,isDone,updatedInfo] = ...
    step(env,zeroAction);

assert(isequal(size(nextObservation),[15 1]));

assert(all(isfinite(nextObservation)));

assert(isscalar(reward) && isfinite(reward));

assert(islogical(isDone) && isscalar(isDone));

assert(~isDone);

assert(updatedInfo.stepCount==1);

assert(updatedInfo.failureReason=="none");

assert(~updatedInfo.safetyFailure);

assert(norm(updatedInfo.q-initialInfo.q)<1e-12);

% Target should move while the robot remains stationary.

targetDisplacement = norm( ...
    updatedInfo.targetPosition-initialInfo.targetPosition);

expectedDisplacement = ...
    norm(initialInfo.targetVelocity)*cfg.dt;

assert(abs(targetDisplacement-expectedDisplacement)<1e-10);

assert(abs(updatedInfo.episodeReturn-reward)<1e-12);

assert(abs(updatedInfo.rewardHistory(1)-reward)<1e-12);

assert(env.Info.stepCount==1);

fprintf("\n===== ONE-STEP VALIDATION =====\n");

fprintf("Observation dimension: %d\n", ...
    numel(nextObservation));

fprintf("Reward: %.8f\n",reward);

fprintf("Target displacement: %.6f mm\n", ...
    targetDisplacement*1000);

fprintf("Expected displacement: %.6f mm\n", ...
    expectedDisplacement*1000);

fprintf("Episode terminated: %d\n",isDone);

disp("PASS: Environment transition.");

%% 7. Test episode reset isolation

resetObservation = reset(env);

resetInfo = env.Info;

assert(isequal(size(resetObservation),[15 1]));

assert(all(isfinite(resetObservation)));

assert(resetInfo.stepCount==0);

assert(resetInfo.episodeReturn==0);

assert(~resetInfo.isDone);

assert(~resetInfo.finalWindowViolation);

assert(resetInfo.failureReason=="none");

assert(resetInfo.resetValidation.Valid);

assert(all(isnan(resetInfo.rewardHistory)));

assert(all(isnan(resetInfo.rawActionHistory),"all"));

assert(all(isnan(resetInfo.appliedActionHistory),"all"));

assert(all(isnan(resetInfo.qHistory(2:end,:)),"all"));

assert(all(isnan(resetInfo.targetHistory(2:end,:)),"all"));

assert(all(isnan( ...
    resetInfo.trackingDistanceHistory(2:end))));

assert(~isfield(resetInfo,"lastStepInfo"));

assert(env.Info.stepCount==0);

disp("PASS: Previous episode history cleared.");

%% 8. Save validation evidence

validationSummary = struct();

validationSummary.environmentClass = class(env);

validationSummary.observationDimension = obsSpec.Dimension;

validationSummary.actionDimension = actSpec.Dimension;

validationSummary.actionLowerLimit = actSpec.LowerLimit;

validationSummary.actionUpperLimit = actSpec.UpperLimit;

validationSummary.resetSeed = resetSeed;

validationSummary.automaticValidation = true;

validationSummary.explicitValidation = true;

validationSummary.resetPassed = true;

validationSummary.transitionPassed = true;

validationSummary.resetIsolationPassed = true;

save(fullfile(resultsDir, ...
    "P02E_rlFunctionEnv_Validation.mat"), ...
    "cfg", ...
    "obsSpec", ...
    "actSpec", ...
    "resetSeed", ...
    "initialObservation", ...
    "initialInfo", ...
    "zeroAction", ...
    "nextObservation", ...
    "reward", ...
    "isDone", ...
    "updatedInfo", ...
    "resetObservation", ...
    "resetInfo", ...
    "validationSummary");

%% 9. Final report

fprintf("\n");
fprintf("====================================\n");
fprintf("STEP 02E - VALIDATION PASSED\n");
fprintf("====================================\n");

fprintf("rlFunctionEnv construction: PASS\n");

fprintf("Observation specification: PASS\n");

fprintf("Action specification: PASS\n");

fprintf("Reset callback: PASS\n");

fprintf("Step callback: PASS\n");

fprintf("Episode state transfer: PASS\n");

fprintf("Reset isolation: PASS\n");

fprintf("\nEvidence saved to:\n%s\n",resultsDir);

fprintf("====================================\n");
