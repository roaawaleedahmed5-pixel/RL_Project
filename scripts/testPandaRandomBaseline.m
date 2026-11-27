
%% STEP 02D - RANDOM POLICY BASELINE (30 CASES)

clear;
clc;
close all;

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

numCases = cfg.numEvalCases;

assert(numCases==30, ...
    "Progress 2 baseline requires exactly 30 cases.");

N = cfg.maxSteps;

%% 2. Independent random streams

resetSeed = cfg.evalSeed;
actionSeed = cfg.evalSeed+1;

resetStream = RandStream( ...
    "mt19937ar","Seed",resetSeed);

actionStream = RandStream( ...
    "mt19937ar","Seed",actionSeed);

resetStreamInitialState = resetStream.State;
actionStreamInitialState = actionStream.State;

%% 3. Results directory

resultsDir = fullfile(projectRoot, ...
    "results","progress2","validation", ...
    "random_policy_baseline");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

%% 4. Initialize result arrays

episodeSteps = zeros(numCases,1);
episodeSimTime = zeros(numCases,1);
episodeWallTime = zeros(numCases,1);

episodeReturn = zeros(numCases,1);

episodeSuccess = false(numCases,1);
episodeSafetyFailure = false(numCases,1);

episodeFailureReason = strings(numCases,1);

finalWindowViolation = false(numCases,1);

finalWindowMaxError = nan(numCases,1);
finalWindowMeanError = nan(numCases,1);
finalWindowSampleCount = zeros(numCases,1);

jointLimitCount = zeros(numCases,1);
selfCollisionCount = zeros(numCases,1);
workspaceViolationCount = zeros(numCases,1);
invalidNumericCount = zeros(numCases,1);

actionClipCount = zeros(numCases,1);

meanAbsAction = zeros(numCases,1);
maxAbsAction = zeros(numCases,1);

sumSquaredActionChanges = zeros(numCases,1);

resetAttempts = zeros(numCases,1);

caseInitialQ = nan(7,numCases);
caseInitialTCP = nan(3,numCases);
caseTargetSpeed = nan(numCases,1);

caseInitialObservation = nan( ...
    cfg.observation.dimension,numCases);

caseTargetDirection = repmat( ...
    cfg.target.direction(:),1,numCases);

% Preserve every episode's actual actions and full state history.
randomActionSequences = cell(numCases,1);
episodeLogs = cell(numCases,1);

%% 5. Run the 30 random-policy episodes

fprintf("\n");
fprintf("============================================\n");
fprintf("PANDA RANDOM POLICY BASELINE\n");
fprintf("============================================\n");

fprintf("Number of cases: %d\n",numCases);
fprintf("Reset seed: %d\n",resetSeed);
fprintf("Action seed: %d\n",actionSeed);
fprintf("Action range: [%.3f, %.3f] rad\n", ...
    cfg.action.lower(1),cfg.action.upper(1));

fprintf("Episode horizon: %d steps\n",N);

for episode = 1:numCases

    fprintf("\n--------------------------------------------\n");
    fprintf("CASE %02d / %02d\n",episode,numCases);
    fprintf("--------------------------------------------\n");

    caseTimer = tic;

    %% 5.1 Generate an independent valid reset

    [initialObservation,L] = resetPandaTrackingEnv( ...
        robot,robotTCP,cfg, ...
        "sampled",resetStream,skipPairs);

    % Verify fresh episode initialization.

    assert(L.stepCount==0);
    assert(L.episodeReturn==0);
    assert(~L.isDone);
    assert(~L.finalWindowViolation);
    assert(L.resetMode=="sampled");
    assert(L.resetValidation.Valid);

    assert(numel(initialObservation)==15);
    assert(all(isfinite(initialObservation)));

    assert(all(isnan(L.rewardHistory)));

    assert(all(isnan(L.rawActionHistory),"all"));

    assert(all(isnan(L.appliedActionHistory),"all"));

    assert(all(isnan(L.qHistory(2:end,:)),"all"));
    
    % Store the exact evaluation case.

    caseInitialQ(:,episode) = L.q;
    caseInitialTCP(:,episode) = L.initialTCPPosition;
    caseTargetSpeed(episode) = L.targetSpeed;

    caseInitialObservation(:,episode) = initialObservation;

    resetAttempts(episode) = L.resetAttemptCount;

    %% 5.2 Execute random actions

    actionLog = nan(N,7);

    isDone = false;

    while ~isDone

        k = L.stepCount+1;

        % Independent uniform random action for each joint.

        action = cfg.action.lower(:) + ...
            rand(actionStream,7,1).* ...
            (cfg.action.upper(:)-cfg.action.lower(:));

        % Verify that the random policy obeys action bounds.

        assert(all(action>=cfg.action.lower(:)-1e-12));
        assert(all(action<=cfg.action.upper(:)+1e-12));

        actionLog(k,:) = action';

        % Execute the actual environment transition.

        [nextObservation,reward,isDone,L] = ...
            stepPandaTrackingEnv( ...
            action,L,robot,cfg,skipPairs);

        assert(numel(nextObservation)==15);
        assert(all(isfinite(nextObservation)));

        assert(L.stepCount==k);

        assert(isfinite(reward));

    end

    %% 5.3 Validate episode completion

    steps = L.stepCount;

    assert(steps>=1 && steps<=N);

    assert(L.isDone);
    assert(L.doneHistory(steps));

    assert(nnz(L.doneHistory(1:steps))==1);

    assert(all(isfinite(L.rewardHistory(1:steps))));

    % The accumulated return must match the reward history.

    calculatedReturn = sum(L.rewardHistory(1:steps));

    assert(abs(calculatedReturn-L.episodeReturn)<1e-8);

    % Random actions should never require clipping.

    clippedCount = nnz(L.actionClippedHistory(1:steps));

    assert(clippedCount==0, ...
        "Random policy generated an out-of-range action.");

    %% 5.4 Store episode metrics

    episodeSteps(episode) = steps;

    episodeSimTime(episode) = steps*cfg.dt;

    episodeWallTime(episode) = toc(caseTimer);

    episodeReturn(episode) = L.episodeReturn;

    episodeSuccess(episode) = L.taskSuccess;

    episodeSafetyFailure(episode) = L.safetyFailure;

    episodeFailureReason(episode) = L.failureReason;

    finalWindowViolation(episode) = ...
        L.finalWindowViolation;

    finalWindowMaxError(episode) = ...
        L.finalWindowMaxError;

    finalWindowMeanError(episode) = ...
        L.finalWindowMeanError;

    finalWindowSampleCount(episode) = ...
        L.finalWindowSampleCount;

    jointLimitCount(episode) = ...
        nnz(L.jointLimitViolationHistory(1:steps));

    selfCollisionCount(episode) = ...
        nnz(L.selfCollisionHistory(1:steps));

    workspaceViolationCount(episode) = ...
        nnz(L.tcpWorkspaceViolationHistory(1:steps));

    invalidNumericCount(episode) = ...
        nnz(L.invalidNumericHistory(1:steps));

    actionClipCount(episode) = clippedCount;

    appliedActions = L.appliedActionHistory(1:steps,:);

    meanAbsAction(episode) = mean(abs(appliedActions),"all");

    maxAbsAction(episode) = max(abs(appliedActions),[],"all");

    if steps>1

        actionDifferences = diff(appliedActions,1,1);

        sumSquaredActionChanges(episode) = ...
            sum(actionDifferences.^2,"all");

    end

    randomActionSequences{episode} = actionLog(1:steps,:);

    episodeLogs{episode} = L;

    %% 5.5 Display case result

    fprintf("Steps: %d / %d\n",steps,N);

    fprintf("Simulated time: %.2f s\n", ...
        episodeSimTime(episode));

    fprintf("Episode return: %.6f\n", ...
        episodeReturn(episode));

    fprintf("Success: %d\n",episodeSuccess(episode));

    fprintf("Safety failure: %d\n", ...
        episodeSafetyFailure(episode));

    fprintf("Failure reason: %s\n", ...
        episodeFailureReason(episode));

    fprintf("Wall-clock time: %.3f s\n", ...
        episodeWallTime(episode));

end

%% 6. Aggregate statistics

successCount = sum(episodeSuccess);

failureCount = numCases-successCount;

successRate = successCount/numCases;

returnStatistics = struct();

returnStatistics.mean = mean(episodeReturn);
returnStatistics.median = median(episodeReturn);
returnStatistics.std = std(episodeReturn,0);
returnStatistics.minimum = min(episodeReturn);
returnStatistics.maximum = max(episodeReturn);

stepStatistics = struct();

stepStatistics.mean = mean(episodeSteps);
stepStatistics.median = median(episodeSteps);
stepStatistics.std = std(episodeSteps,0);
stepStatistics.minimum = min(episodeSteps);
stepStatistics.maximum = max(episodeSteps);

meanFinalMaxError = mean(finalWindowMaxError,"omitnan");
meanFinalMeanError = mean(finalWindowMeanError,"omitnan");

fullHorizonCount = sum(episodeSteps==N);

safetyFailureCount = sum(episodeSafetyFailure);

totalJointLimitViolations = sum(jointLimitCount);
totalSelfCollisions = sum(selfCollisionCount);
totalWorkspaceViolations = sum(workspaceViolationCount);
totalInvalidNumeric = sum(invalidNumericCount);

totalActionClips = sum(actionClipCount);

%% 7. Failure-reason statistics

reasonLabels = [ ...
    "none";
    "tracking_failure";
    "joint_limit";
    "self_collision";
    "tcp_outside_workspace";
    "invalid_numeric_state"];

reasonCounts = zeros(numel(reasonLabels),1);

for k = 1:numel(reasonLabels)

    reasonCounts(k) = sum( ...
        episodeFailureReason==reasonLabels(k));

end

failureReasonTable = table( ...
    reasonLabels,reasonCounts, ...
    'VariableNames', ...
    {'FailureReason','NumberOfEpisodes'});

%% 8. Per-case results table

caseResults = table( ...
    (1:numCases)', ...
    caseTargetSpeed, ...
    resetAttempts, ...
    episodeSteps, ...
    episodeSimTime, ...
    episodeWallTime, ...
    episodeReturn, ...
    episodeSuccess, ...
    episodeSafetyFailure, ...
    episodeFailureReason, ...
    finalWindowViolation, ...
    finalWindowMaxError, ...
    finalWindowMeanError, ...
    finalWindowSampleCount, ...
    jointLimitCount, ...
    selfCollisionCount, ...
    workspaceViolationCount, ...
    invalidNumericCount, ...
    actionClipCount, ...
    meanAbsAction, ...
    maxAbsAction, ...
    sumSquaredActionChanges, ...
    'VariableNames',{ ...
    'Case', ...
    'TargetSpeed_mps', ...
    'ResetAttempts', ...
    'Steps', ...
    'SimulatedTime_s', ...
    'WallTime_s', ...
    'EpisodeReturn', ...
    'Success', ...
    'SafetyFailure', ...
    'FailureReason', ...
    'FinalWindowViolation', ...
    'FinalWindowMaxError_m', ...
    'FinalWindowMeanError_m', ...
    'FinalWindowSampleCount', ...
    'JointLimitViolations', ...
    'SelfCollisionViolations', ...
    'WorkspaceViolations', ...
    'InvalidNumericViolations', ...
    'ActionClips', ...
    'MeanAbsAction_rad', ...
    'MaxAbsAction_rad', ...
    'SumSquaredActionChanges'});

%% 9. Freeze evaluation cases for future comparisons

evaluationCases = struct();

evaluationCases.q = caseInitialQ;

evaluationCases.targetSpeed = caseTargetSpeed;

evaluationCases.targetDirection = caseTargetDirection;

evaluationCases.initialTCP = caseInitialTCP;

evaluationCases.initialObservation = caseInitialObservation;

evaluationCases.resetAttempts = resetAttempts;

evaluationCases.resetSeed = resetSeed;

evaluationCases.numberOfCases = numCases;

evaluationCases.configurationVersion = cfg.version;

%% 10. Summary metrics

metrics = struct();

metrics.numberOfCases = numCases;

metrics.successCount = successCount;

metrics.failureCount = failureCount;

metrics.successRate = successRate;

metrics.successRatePercent = 100*successRate;

metrics.returnStatistics = returnStatistics;

metrics.stepStatistics = stepStatistics;

metrics.meanFinalWindowMaximumError_m = meanFinalMaxError;

metrics.meanFinalWindowMeanError_m = meanFinalMeanError;

metrics.fullHorizonEpisodes = fullHorizonCount;

metrics.safetyFailureCount = safetyFailureCount;

metrics.jointLimitViolations = totalJointLimitViolations;

metrics.selfCollisions = totalSelfCollisions;

metrics.workspaceViolations = totalWorkspaceViolations;

metrics.invalidNumericViolations = totalInvalidNumeric;

metrics.actionClippingEvents = totalActionClips;

metrics.meanWallTime_s = mean(episodeWallTime);

metrics.totalWallTime_s = sum(episodeWallTime);

metrics.failureReasonTable = failureReasonTable;

metrics.resetSeed = resetSeed;

metrics.actionSeed = actionSeed;

metrics.actionDistribution = ...
    "Independent uniform sampling within configured action bounds";

%% 11. Plot the baseline results

fig = figure("Color","w", ...
    "Position",[100 100 1250 850]);

tiledlayout(fig,2,2, ...
    "TileSpacing","compact", ...
    "Padding","compact");

%% 11.1 Episode returns

nexttile;

bar(1:numCases,episodeReturn);

hold on;

yline(returnStatistics.mean,"r--", ...
    "Mean return","LineWidth",1.5);

grid on;

xlabel("Episode");
ylabel("Cumulative return");

title("Random Policy - Returns per Case");

%% 11.2 Return distribution

nexttile;

histogram(episodeReturn);

hold on;

xline(returnStatistics.mean,"r--", ...
    "Mean return","LineWidth",1.5);

grid on;

xlabel("Episode return");
ylabel("Number of cases");

title("Return Distribution");

%% 11.3 Success and failure

nexttile;

bar([successCount failureCount]);

xticks([1 2]);

xticklabels(["Success","Failure"]);

ylabel("Number of episodes");

ylim([0 numCases+2]);

grid on;

title(sprintf("Success Rate: %.2f%%", ...
    metrics.successRatePercent));

%% 11.4 Episode lengths

nexttile;

bar(1:numCases,episodeSteps);

hold on;

yline(N,"r--","Maximum horizon", ...
    "LineWidth",1.5);

grid on;

xlabel("Episode");
ylabel("Number of steps");

title("Episode Lengths");

sgtitle("Panda - 30-Case Random Policy Baseline", ...
    "FontWeight","bold");

savefig(fig,fullfile(resultsDir, ...
    "P02D_RandomPolicy_Summary.fig"));

exportgraphics(fig,fullfile(resultsDir, ...
    "P02D_RandomPolicy_Summary.png"), ...
    "Resolution",200);

%% 12. Failure-reason plot

figFailure = figure("Color","w", ...
    "Position",[150 150 1000 550]);

bar(1:numel(reasonLabels),reasonCounts);

xticks(1:numel(reasonLabels));

xticklabels(reasonLabels);

xtickangle(25);

ylabel("Number of episodes");

grid on;

title("Random Policy - Episode Outcome Distribution");

savefig(figFailure,fullfile(resultsDir, ...
    "P02D_RandomPolicy_FailureReasons.fig"));

exportgraphics(figFailure,fullfile(resultsDir, ...
    "P02D_RandomPolicy_FailureReasons.png"), ...
    "Resolution",200);

%% 13. Save evidence

resetStreamFinalState = resetStream.State;

actionStreamFinalState = actionStream.State;

save(fullfile(resultsDir, ...
    "P02D_RandomPolicy_Baseline.mat"), ...
    "cfg", ...
    "metrics", ...
    "caseResults", ...
    "failureReasonTable", ...
    "evaluationCases", ...
    "randomActionSequences", ...
    "episodeLogs", ...
    "episodeReturn", ...
    "episodeSteps", ...
    "episodeSuccess", ...
    "episodeFailureReason", ...
    "episodeWallTime", ...
    "resetSeed", ...
    "actionSeed", ...
    "resetStreamInitialState", ...
    "resetStreamFinalState", ...
    "actionStreamInitialState", ...
    "actionStreamFinalState", ...
    "-v7.3");

writetable(caseResults,fullfile(resultsDir, ...
    "P02D_RandomPolicy_CaseResults.csv"));

writetable(failureReasonTable,fullfile(resultsDir, ...
    "P02D_RandomPolicy_FailureReasons.csv"));

%% 14. Final report

fprintf("\n");
fprintf("============================================\n");
fprintf("STEP 02D - RANDOM POLICY BASELINE RESULTS\n");
fprintf("============================================\n");

fprintf("Number of cases: %d\n",numCases);

fprintf("Successful episodes: %d\n",successCount);

fprintf("Failed episodes: %d\n",failureCount);

fprintf("Success rate: %.2f %%\n", ...
    metrics.successRatePercent);

fprintf("\nRETURN STATISTICS\n");

fprintf("Mean: %.6f\n",returnStatistics.mean);

fprintf("Median: %.6f\n",returnStatistics.median);

fprintf("Standard deviation: %.6f\n",returnStatistics.std);

fprintf("Minimum: %.6f\n",returnStatistics.minimum);

fprintf("Maximum: %.6f\n",returnStatistics.maximum);

fprintf("\nEPISODE LENGTH STATISTICS\n");

fprintf("Mean: %.2f steps\n",stepStatistics.mean);

fprintf("Median: %.2f steps\n",stepStatistics.median);

fprintf("Full-horizon episodes: %d\n",fullHorizonCount);

fprintf("\nSAFETY STATISTICS\n");

fprintf("Safety failures: %d\n",safetyFailureCount);

fprintf("Joint-limit violations: %d\n", ...
    totalJointLimitViolations);

fprintf("Self-collisions: %d\n",totalSelfCollisions);

fprintf("Workspace violations: %d\n", ...
    totalWorkspaceViolations);

fprintf("Invalid numeric states: %d\n", ...
    totalInvalidNumeric);

fprintf("Action clipping events: %d\n",totalActionClips);

fprintf("\nFAILURE REASONS\n");

disp(failureReasonTable);

fprintf("Mean wall-clock time per case: %.3f s\n", ...
    metrics.meanWallTime_s);

fprintf("Total wall-clock time: %.3f s\n", ...
    metrics.totalWallTime_s);

fprintf("\nEvidence saved to:\n%s\n",resultsDir);

fprintf("\n============================================\n");
fprintf("STEP 02D - BASELINE COMPLETED\n");
fprintf("============================================\n");
