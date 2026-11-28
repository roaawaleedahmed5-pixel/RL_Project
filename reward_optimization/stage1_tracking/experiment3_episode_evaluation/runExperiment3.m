function runExperiment3(reuseTrajectoryEvidence)
% Run from the repository root after adding this experiment folder to the path.
arguments
    reuseTrajectoryEvidence (1,1) logical = false
end
folder = fileparts(mfilename("fullpath"));
stage = fileparts(folder);
root = fileparts(fileparts(stage));
addpath(fullfile(root,"config"),genpath(fullfile(root,"src")),fullfile(stage,"functions"));
out = fullfile(folder,"results");
data = fullfile(out,"data");
logs = fullfile(out,"logs");
figures = fullfile(out,"figures");
for dest = [string(data) string(logs) string(figures)]
    if ~isfolder(dest)
        mkdir(dest);
    end
end
logFile = fullfile(logs,"experiment3-test-log.txt");
if isfile(logFile)
    delete(logFile);
end
diary(logFile);
cleanup = onCleanup(@() diary("off")); %#ok<NASGU>
cfg = frankaTrackingConfig();
opt = experiment3Config();
fprintf("Experiment 3 | MATLAB %s | tuning seeds %s | reserved evaluation seed %d unused.\n", ...
    version,num2str(opt.seeds),cfg.evalSeed);
assert(all(~ismember(opt.seeds,[cfg.evalSeed cfg.trainSeed cfg.reset.sampleSeed])));
assert(isequal([cfg.posTol cfg.reward.trackingWeight cfg.reward.toleranceBonus ...
    cfg.reward.actionWeight cfg.reward.terminalSuccessBonus cfg.reward.terminalTrackingFailurePenalty ...
    cfg.reward.safetyFailurePenalty cfg.dt cfg.maxSteps cfg.finalAssessmentSteps+1], ...
    [.020 1 .25 .01 25 -10 -25 .05 400 101]));
assertSuccess(runtests(fullfile(stage,"tests")));
assertSuccess(runtests(fullfile(folder,"tests")));
trajectoryFile = fullfile(data,"trajectory_evidence.mat");
if reuseTrajectoryEvidence
    bundle = load(trajectoryFile);
    assert(isequal(bundle.cfg,cfg) && isequal(bundle.opt,opt));
    episodes = bundle.episodes;
    profiles = bundle.profiles;
    baseline = bundle.baseline;
    rejections = bundle.rejections;
    branches = bundle.branches;
    fprintf("Loaded verified original-environment trajectories from local evidence.\n");
else
    [episodes,profiles,baseline,rejections,branches] = collectExperiment3(root,stage,cfg,opt);
    save(trajectoryFile,"episodes","profiles","baseline","rejections","branches","cfg","opt","-v7.3");
end
assert(all(baseline.MaxHistoryDifference<1e-9));
assert(all(abs(baseline.R0Return-[34.949077018;524.987028385])<1e-8));
fprintf("Baseline returns %.9f and %.9f; maximum transition difference %.3g.\n", ...
    baseline.R0Return,max(baseline.MaxHistoryDifference));
fprintf("Matched genuine bounded safety failures: %d; rejected ordinary constructions: %d.\n", ...
    nnz(branches.BoundedStatus=="genuine_bounded"),height(rejections));
[metrics,returns,transitions,safety,coverage] = analyzeExperiment3(episodes,branches,stage,cfg,opt);
[pairs,rankings,skipped] = rankExperiment3(metrics,returns,opt);
tables = {metrics,returns,safety,coverage,pairs,rankings,skipped,baseline,rejections,branches};
names = ["scenario_metrics","episode_returns","safety_remaining_returns","corrective_coverage", ...
    "paired_margins","ranking_summary","skipped_pairs","baseline_replay","rejected_scenarios","safety_branches"];
for i = 1:numel(names)
    writetable(tables{i},fullfile(data,names(i)+".csv"));
end
writetable(transitionTable(transitions,episodes),fullfile(data,"transition_components.csv"));
save(fullfile(data,"reward_evidence.mat"),"metrics","returns","transitions","safety","coverage", ...
    "pairs","rankings","skipped","cfg","opt","-v7.3");
makeExperiment3Figures(episodes,metrics,returns,transitions,safety,coverage,rankings,opt,cfg,figures);
fprintf("Verified both archived histories against the original environment; saved rewards match computed R0.\n");
fprintf("Verified zero-weight identity, exact R2 inside tolerance, all component sums and R1 discounted/undiscounted identities.\n");
fprintf("Computed returns for executed transitions only at gamma %s.\n",num2str(opt.gammas));
fprintf("Saved %d synthetic and %d Panda cases, %d ranking rows and %d skipped comparisons.\n", ...
    nnz(metrics.Level=="Synthetic"),nnz(metrics.Level=="Panda"),height(pairs),height(skipped));
fprintf("No RL agents trained. Six PNG and FIG pairs saved. Experiment 3 completed.\n");
end

function result = transitionTable(X,E)
out = cell(numel(X),1);
for i = 1:numel(X)
    x = X(i);
    n = numel(x.Steps);
    desiredAlong = nan(n,1);
    desiredLateral = nan(n,1);
    if ~isempty(E(i).DesiredAlongMM)
        desiredAlong = E(i).DesiredAlongMM(2:n+1);
        desiredLateral = E(i).DesiredLateralMM(2:n+1);
    end
    z = table(repmat(E(i).Level,n,1),repmat(x.ID,n,1),x.Steps,x.PreviousMM,x.NextMM, ...
        x.SignedAlongMM,x.OffAxisMM,desiredAlong,desiredLateral,E(i).Action,'VariableNames', ...
        ["Level","ID","Step","PreviousErrorMM","NextErrorMM","SignedAlongMM","OffAxisMM", ...
        "DesiredAlongMM","DesiredLateralMM","AppliedActionRad"]);
    names = x.Variants+"_"+replace(compose("%0.3f",x.Weights),".","p");
    rewardTable = array2table(x.Rewards,'VariableNames',cellstr(names'));
    out{i} = [z x.Components rewardTable];
end
result = vertcat(out{:});
end
