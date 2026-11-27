
%% STEP 02E - FULL EPISODE INTEGRATION VALIDATION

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

%% 2. Create the actual RL environment

% Nominal reset makes the expected outcome deterministic.
env = createPandaTrackingEnv( ...
    cfg,"nominal",cfg.reset.sampleSeed);

assert(isa(env,"rl.env.rlFunctionEnv"));

%% 3. Initialize a fresh episode

obs0 = reset(env);
L0 = env.Info;

assert(isequal(size(obs0),[15 1]));
assert(L0.stepCount==0);
assert(L0.episodeReturn==0);
assert(~L0.isDone);
assert(L0.resetValidation.Valid);

initialQ = L0.q;
initialTarget = L0.targetPosition;

N = cfg.maxSteps;

rewards = nan(N,1);
errors = nan(N,1);
doneFlags = false(N,1);
violationFlags = false(N,1);

fprintf("\n====================================\n");
fprintf("FULL EPISODE TEST - rlFunctionEnv\n");
fprintf("====================================\n");

%% 4. Execute all transitions through rlFunctionEnv

for k = 1:N

    % Zero action: the target moves, but Panda stays still.
    action = zeros(7,1);

    [obs,reward,isDone,L] = step(env,action);

    assert(isequal(size(obs),[15 1]));
    assert(all(isfinite(obs)));
    assert(isfinite(reward));
    assert(L.stepCount==k);
    assert(env.Info.stepCount==k);

    % Panda must remain stationary.
    assert(norm(L.q-initialQ)<1e-10);

    % Check target position independently.
    expectedTarget = ...
        initialTarget + k*cfg.dt*L0.targetVelocity;

    assert(norm(L.targetPosition-expectedTarget)<1e-9);

    rewards(k) = reward;
    errors(k) = L.trackingDistanceHistory(k+1);
    doneFlags(k) = isDone;
    violationFlags(k) = L.finalWindowViolation;

    % Early termination would be incorrect here.
    if k<N
        assert(~isDone, ...
            "Environment terminated before step 400.");
    end

end

%% 5. Verify the terminal state

assert(isDone);
assert(L.isDone);

assert(L.stepCount==N);

assert(~L.taskSuccess);
assert(~L.safetyFailure);

assert(L.failureReason=="tracking_failure");

assert(L.finalWindowViolation);

assert(L.finalWindowSampleCount== ...
    cfg.finalAssessmentSteps+1);

assert(abs(L.finalWindowMaxError-0.2)<1e-9);

assert(abs(rewards(end)- ...
    cfg.reward.terminalTrackingFailurePenalty)<1e-8);

% Termination must occur exactly once.
assert(~any(doneFlags(1:N-1)));
assert(doneFlags(N));
assert(nnz(doneFlags)==1);

% No safety violations should occur.
assert(~any(L.safetyFailureHistory(1:N)));

%% 6. Verify final-window timing

firstFlagStep = find( ...
    violationFlags,1,"first");

expectedFirstStep = ...
    cfg.maxSteps-cfg.finalAssessmentSteps;

assert(firstFlagStep==expectedFirstStep);

assert(~any(violationFlags(1:firstFlagStep-1)));
assert(all(violationFlags(firstFlagStep:end)));

%% 7. Verify accumulated reward

calculatedReturn = sum(rewards);

assert(abs(calculatedReturn-L.episodeReturn)<1e-8);

assert(norm(L.rewardHistory(1:N)-rewards)<1e-9);

%% 8. Display episode results

fprintf("\n===== TERMINAL VALIDATION =====\n");

fprintf("Executed steps: %d\n",L.stepCount);
fprintf("Simulated duration: %.2f s\n",N*cfg.dt);

fprintf("Final tracking error: %.6f mm\n", ...
    errors(end)*1000);

fprintf("First violation step: %d\n",firstFlagStep);

fprintf("Final-window samples: %d\n", ...
    L.finalWindowSampleCount);

fprintf("Terminal reward: %.6f\n",rewards(end));

fprintf("Episode return: %.6f\n",L.episodeReturn);

fprintf("Failure reason: %s\n",L.failureReason);
fprintf("Task success: %d\n",L.taskSuccess);
fprintf("Safety failure: %d\n",L.safetyFailure);
fprintf("Episode terminated: %d\n",isDone);

fprintf("\nPASS: Full episode completed through rlFunctionEnv.\n");

%% 9. Reset after terminal episode

newObs = reset(env);
newInfo = env.Info;

assert(isequal(size(newObs),[15 1]));

assert(newInfo.stepCount==0);
assert(newInfo.episodeReturn==0);

assert(~newInfo.isDone);
assert(~newInfo.finalWindowViolation);

assert(newInfo.failureReason=="none");
assert(newInfo.resetValidation.Valid);

assert(all(isnan(newInfo.rewardHistory)));

assert(all(isnan(newInfo.rawActionHistory),"all"));
assert(all(isnan(newInfo.appliedActionHistory),"all"));

assert(all(isnan(newInfo.qHistory(2:end,:)),"all"));

assert(~isfield(newInfo,"lastStepInfo"));

fprintf("PASS: Fresh reset after terminal episode.\n");

%% 10. Plot full-episode behavior

t = (1:N)'*cfg.dt;

fig = figure("Color","w", ...
    "Position",[100 100 1100 850]);

tiledlayout(3,1, ...
    "TileSpacing","compact", ...
    "Padding","compact");

% Reward
nexttile;

plot(t,rewards,"LineWidth",1.5);

grid on;
xlabel("Time (s)");
ylabel("Reward");
title("Reward through rlFunctionEnv");

% Tracking error
nexttile;

plot(t,errors*1000,"LineWidth",1.5);
hold on;

yline(cfg.posTol*1000,"r--", ...
    "20 mm tolerance");

xline(cfg.duration-cfg.finalAssessmentTime,"k--", ...
    "Assessment begins");

grid on;
xlabel("Time (s)");
ylabel("Tracking error (mm)");
title("Moving-target tracking error");

% Flags
nexttile;

stairs(t,double(violationFlags),"LineWidth",1.5);
hold on;

stairs(t,double(doneFlags),"LineWidth",1.5);

ylim([-0.05 1.05]);
yticks([0 1]);

grid on;
xlabel("Time (s)");
ylabel("Boolean value");

legend("Final-window violation", ...
    "Episode termination","Location","best");

title("Violation and termination flags");

sgtitle("Panda - Full rlFunctionEnv Episode");

%% 11. Save evidence

savefig(fig,fullfile(resultsDir, ...
    "P02E_FullEpisode.fig"));

exportgraphics(fig,fullfile(resultsDir, ...
    "P02E_FullEpisode.png"),"Resolution",200);

results = struct();

results.steps = N;
results.duration = N*cfg.dt;
results.finalError = errors(end);
results.firstFlagStep = firstFlagStep;
results.finalWindowSamples = L.finalWindowSampleCount;
results.terminalReward = rewards(end);
results.episodeReturn = L.episodeReturn;
results.failureReason = L.failureReason;
results.isDone = isDone;
results.resetAfterTerminalPassed = true;

save(fullfile(resultsDir, ...
    "P02E_FullEpisode_Validation.mat"), ...
    "cfg","results","rewards","errors", ...
    "doneFlags","violationFlags", ...
    "L0","L","newInfo","newObs","-v7.3");

fprintf("\n====================================\n");
fprintf("STEP 02E - FULL EPISODE PASSED\n");
fprintf("====================================\n");

fprintf("Evidence saved successfully.\n");
