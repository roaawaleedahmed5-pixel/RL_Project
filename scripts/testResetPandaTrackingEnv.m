
%% STEP 02B.3 - TEST PANDA RESET FUNCTION
% Project: Franka Moving-Target Tracking RL
% MATLAB R2025b

clear; clc; close all;


%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));

% Scripts is directly inside the project root
projectRoot = fileparts(scriptDir);

% Add source and configuration folders
addpath(genpath(fullfile(projectRoot,"src")));
addpath(fullfile(projectRoot,"config"));

% Results destinations
resultsDir = fullfile(projectRoot, ...
    "results","progress2","validation");

figDir = fullfile(projectRoot, ...
    "results","progress2","figures");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

if ~isfolder(figDir)
    mkdir(figDir);
end

fprintf("Project root: %s\n",projectRoot);

%% 2. Load robot and configuration
cfg = frankaTrackingConfig();

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

% Create the robot model with the selected TCP frame
robotTCP = copy(robot);

handBody = getBody(robotTCP,"panda_link8");

addFrame(handBody,"panda_tcp", ...
    "panda_link8",cfg.T_F_TCP);

skipPairs = pandaCollisionSkipPairs(robot);

%% 3. Test nominal reset
[obsNominal,logNominal] = ...
    resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

assert(numel(obsNominal)==15);
assert(norm(logNominal.q-cfg.qReady)<1e-12);
assert(logNominal.stepCount==0);
assert(logNominal.finalWindowViolation==false);
assert(logNominal.resetValidation.Valid);

disp("PASS: Nominal reset.");

%% 4. Test sampled reset reproducibility
streamA = RandStream("mt19937ar", ...
    "Seed",cfg.reset.sampleSeed);

streamB = RandStream("mt19937ar", ...
    "Seed",cfg.reset.sampleSeed);

[obsA,logA] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"sampled",streamA,skipPairs);

[obsB,logB] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"sampled",streamB,skipPairs);

assert(norm(logA.q-logB.q)<1e-12);
assert(abs(logA.targetSpeed-logB.targetSpeed)<1e-12);

assert(norm(obsA-obsB)<1e-12);

disp("PASS: Sampled reset reproducibility.");

%% 5. Verify sampled configuration limits
jointVariation = abs(logA.q-cfg.qReady);

assert(all(jointVariation <= ...
    cfg.reset.full.armHalfRange+1e-12));

assert(logA.targetSpeed >= ...
    cfg.reset.full.speedRange(1));

assert(logA.targetSpeed <= ...
    cfg.reset.full.speedRange(2));

disp("PASS: Sampling ranges.");

%% 6. Verify initial task state
assert(norm(logA.targetPosition- ...
    logA.initialTCPPosition)<1e-12);

assert(norm(logA.initialTrackingError)<1e-9);

assert(norm(logA.targetDirection- ...
    cfg.target.direction)<1e-12);

assert(logA.stepCount==0);
assert(~logA.finalWindowViolation);
assert(logA.episodeReturn==0);

assert(logA.resetValidation.Valid);
assert(logA.resetValidation.SigmaMin >= ...
    cfg.reset.full.sigmaMinFloor);

assert(logA.resetValidation.ConditionNumber <= ...
    cfg.reset.full.conditionCeiling);

assert(logA.resetValidation.TargetLineInsideWorkspace);

disp("PASS: Initial task-state validation.");

%% 7. Save evidence
save(fullfile(resultsDir, ...
    "P02B3_Reset_Smoke_Test.mat"), ...
    "cfg","logNominal","logA","logB", ...
    "obsNominal","obsA","obsB");

fid = fopen(fullfile(resultsDir, ...
    "P02B3_Reset_Smoke_Test.txt"),"w");

fprintf(fid,"STEP 02B.3 - RESET SMOKE TEST\n");
fprintf(fid,"Nominal reset: PASS\n");
fprintf(fid,"Sampled reset: PASS\n");
fprintf(fid,"Reproducibility: PASS\n");
fprintf(fid,"Joint sampling range: PASS\n");
fprintf(fid,"Target initialization: PASS\n");
fprintf(fid,"Dexterity: PASS\n");
fprintf(fid,"Target-line containment: PASS\n");

fprintf(fid,"Sampled sigma_min: %.6f\n", ...
    logA.resetValidation.SigmaMin);

fprintf(fid,"Sampled condition number: %.6f\n", ...
    logA.resetValidation.ConditionNumber);

fprintf(fid,"Sampled target speed: %.6f m/s\n", ...
    logA.targetSpeed);

fclose(fid);

disp("====================================");
disp("STEP 02B.3 - RESET SMOKE TEST PASSED");
disp("====================================");
