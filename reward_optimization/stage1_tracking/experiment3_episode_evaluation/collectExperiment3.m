function [episodes,profiles,baseline,rejections,branches] = collectExperiment3(root,stage,cfg,opt)
robot = loadrobot("frankaEmikaPanda","DataFormat","column");
robotTCP = copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp","panda_link8",cfg.T_F_TCP);
skip = pandaCollisionSkipPairs(robot);
[~,nominal] = resetPandaTrackingEnv(robot,robotTCP,cfg,"nominal",[],skip);
cfgFixed = cfg;
[~,slow] = fixedReset(6,cfgFixed,robot,robotTCP,skip);
[~,middle] = fixedReset(8,cfgFixed,robot,robotTCP,skip);
for j = 1:numel(opt.seeds)
    stream = RandStream("mt19937ar","Seed",opt.seeds(j));
    [~,sample{j}] = resetPandaTrackingEnv(robot,robotTCP,cfg,"sampled",stream,skip); %#ok<AGROW>
end
saved = load(fullfile(root,"results","progress2","validation","hand_constructed_sequences", ...
    "P02C6_HandConstructedSequences.mat"),"actionSequenceA","actionSequenceB","LA","LB");
archive = load(fullfile(stage,"results","data","stage1_tracking_study.mat"),"study");
archive = archive.study.actualRuns;
profiles = experiment3Profiles(cfg.maxSteps);

A = replay(nominal,saved.actionSequenceA,robot,cfg,skip);
B = replay(nominal,saved.actionSequenceB,robot,cfg,skip);
assert(~A.taskSuccess && B.taskSuccess && A.isDone && B.isDone);
historyError = [max(abs(A.rewardHistory-saved.LA.rewardHistory)); ...
    max(abs(B.rewardHistory-saved.LB.rewardHistory))];
returns = [A.episodeReturn;B.episodeReturn];
assert(all(historyError<1e-9) && all(abs(returns-[34.949077018;524.987028385])<1e-8));
baseline = table(["stationary10";"accurate"],returns,historyError,[A.taskSuccess;B.taskSuccess], ...
    'VariableNames',["Scenario","R0Return","MaxHistoryDifference","Success"]);
fprintf("Replayed both archived 400-step baselines: %.9f, %.9f.\n",returns);

rows = cell(0,1);
rejectRows = cell(0,4);
for i = 1:height(profiles)
    def = profiles(i,:);
    d = hypot(def.AlongMM{1},def.LateralMM{1})/1000;
    E = blank(def.ID,def.Group,"Synthetic","profile","",NaN,NaN,def.RecoveryStart);
    E.Error = d;
    E.Action = zeros(cfg.maxSteps,7);
    E.Success = all(d(cfg.maxSteps-cfg.finalAssessmentSteps+1:end)<=cfg.posTol);
    E.Reason = outcome(E.Success);
    E.DesiredAlongMM = def.AlongMM{1};
    E.DesiredLateralMM = def.LateralMM{1};
    rows{end+1,1} = E; %#ok<AGROW>
end

for i = 1:height(profiles)
    def = profiles(i,:);
    source = "new original-environment replay";
    switch def.ID
        case "accurate"
            L = B;
            source = "Progress 2 baseline action replay";
        case "stationary10"
            L = A;
            source = "Progress 2 baseline action replay";
        case "stationary6"
            L = replay(slow,zeros(7,cfg.maxSteps),robot,cfg,skip);
        case "stationary8"
            L = replay(middle,zeros(7,cfg.maxSteps),robot,cfg,skip);
        case "partial"
            L = fromArchive(archive,"Partial-speed reference");
            source = "Stage 1 validated trajectory";
        otherwise
            L = control(nominal,def.AlongMM{1},def.LateralMM{1},robot,robotTCP,cfg,opt,skip);
    end
    accept(def.ID,def.Group,L,source,"nominal",NaN,def.RecoveryStart,def);
end

archived = {
    "archived_fast","C","Error growth then recovery","nominal",NaN,120
    "archived_late","C","Late tracking-loss recovery","nominal",NaN,250
    "archived_sampled","A","Sampled-seed Jacobian reference","sampled46520",46520,NaN
    "archived_lag","C","Intentional 100-step lag","nominal",NaN,100
};
for j = 1:size(archived,1)
    x = archived(j,:);
    assert(~isequal(x{5},cfg.evalSeed));
    accept(x{1},x{2},fromArchive(archive,x{3}),"Stage 1 validated trajectory",x{4},x{5},x{6},[]);
end
sampleIDs = ["accurate","hold15","hold60","fast","gradual","failed_recovery", ...
    "poor_early_success","excellent_late_loss","brief_violation"];
for j = 1:numel(sample)
    s = sample{j};
    tag = "s"+string(opt.seeds(j));
    for id = sampleIDs
        def = profiles(profiles.ID==id,:);
        L = control(s,def.AlongMM{1},def.LateralMM{1},robot,robotTCP,cfg,opt,skip);
        accept(id+"_"+tag,def.Group,L,"new original-environment replay",tag,opt.seeds(j), ...
            def.RecoveryStart,def);
    end
end

% Shared-decision branches use the same full LoggedSignals value.
[physical,branches] = safetyBranches(nominal,archive,robot,robotTCP,cfg,opt,skip);
for j = 1:numel(physical)
    x = physical(j);
    rows{end+1,1} = fromLog(x.ID,"Safety",x.Log,x.Source,x.Condition,NaN,x.RecoveryStart,[],cfg); %#ok<AGROW>
end
episodes = vertcat(rows{:});
rejections = cell2table(rejectRows,'VariableNames',["ID","Condition","Step","Reason"]);
fprintf("Collected %d trajectories and %d rejected ordinary scenario constructions.\n", ...
    numel(episodes),height(rejections));

    function accept(id,group,L,source,condition,seed,recoveryStart,def)
        if L.safetyFailure
            rejectRows(end+1,:) = {id,condition,L.stepCount,string(L.failureReason)};
            fprintf("Rejected ordinary construction %s at step %d: %s\n",id,L.stepCount,L.failureReason);
            return
        end
        rows{end+1,1} = fromLog(id,group,L,source,condition,seed,recoveryStart,def,cfg);
        fprintf("Panda %-29s %7.2f mm peak, %7.2f mm final, %s\n",id, ...
            1000*max(rows{end}.Error),1000*rows{end}.Error(end),rows{end}.Reason);
    end
end

function [o,L] = fixedReset(speed,cfg,robot,robotTCP,skip)
% Only the reset fixture chooses a legal exact speed. All steps use original cfg.
cfg.reset.nominal.speed = speed/1000;
[o,L] = resetPandaTrackingEnv(robot,robotTCP,cfg,"nominal",[],skip);
end

function L = fromArchive(archive,name)
idx = find(string({archive.name})==name);
assert(isscalar(idx),"Missing archived scenario: %s",name);
L = archive(idx).LoggedSignals;
end

function L = replay(L,actions,robot,cfg,skip)
for k = 1:size(actions,2)
    [~,~,done,L] = stepPandaTrackingEnv(actions(:,k),L,robot,cfg,skip);
    if done
        break
    end
end
end

function L = control(L,along,lateral,robot,robotTCP,cfg,opt,skip)
lateralDirection = cross(L.targetDirection,[0;0;1]);
lateralDirection = lateralDirection/norm(lateralDirection);
for k = L.stepCount+1:cfg.maxSteps
    tcp = tcpAt(L,robot,cfg);
    desired = L.targetPosition+cfg.dt*L.targetVelocity - ...
        (along(k+1)*L.targetDirection+lateral(k+1)*lateralDirection)/1000;
    J = positionJacobian(L,robotTCP,cfg);
    raw = opt.feedbackGain*J'/(J*J'+opt.damping^2*eye(3))*(desired-tcp);
    raw = raw/max(1,max(abs(raw))/cfg.maxIncrement);
    [~,~,done,L] = stepPandaTrackingEnv(raw,L,robot,cfg,skip);
    if done
        return
    end
end
end

function tcp = tcpAt(L,robot,cfg)
if L.stepCount==0
    tcp = L.initialTCPPosition;
else
    tcp = L.tcpHistory(L.stepCount+1,:)';
end
end

function J = positionJacobian(L,robotTCP,cfg)
J = geometricJacobian(robotTCP,[L.q;cfg.fingerPositionEach*ones(2,1)],"panda_tcp");
J = J(4:6,1:7);
end

function [runs,branches] = safetyBranches(L,archive,robot,robotTCP,cfg,opt,skip)
% Reach a safe state near the lower x boundary using only checked bounded actions.
x = tcpAt(L,robot,cfg);
while x(1)-cfg.box(1,1)>0.0004 && L.stepCount<opt.safetyDecisions(1)-1
    J = positionJacobian(L,robotTCP,cfg);
    raw = -cfg.maxIncrement*sign(J(1,:))';
    for scale = 2.^-(0:12)
        [~,~,~,proposal] = stepPandaTrackingEnv(raw*scale,L,robot,cfg,skip);
        if ~proposal.safetyFailure
            L = proposal;
            break
        end
    end
    x = tcpAt(L,robot,cfg);
end
c = cell(0,1);
branch = cell(0,10);
for k = opt.safetyDecisions
    continuationActions = zeros(7,k-L.stepCount);
    L = replay(L,continuationActions,robot,cfg,skip);
    assert(L.stepCount==k && ~L.safetyFailure);
    prefix = L;
    stay = replay(prefix,zeros(7,cfg.maxSteps-k),robot,cfg,skip);
    recover = control(prefix,zeros(cfg.maxSteps+1,1),zeros(cfg.maxSteps+1,1),robot,robotTCP,cfg,opt,skip);
    assert(~stay.safetyFailure && ~recover.safetyFailure);
    J = positionJacobian(prefix,robotTCP,cfg);
    action = -cfg.maxIncrement*sign(J(1,:))';
    [~,~,~,failure] = stepPandaTrackingEnv(action,prefix,robot,cfg,skip);
    bounded = all(action>=cfg.action.lower & action<=cfg.action.upper);
    assert(bounded);
    ids = "decision"+string(k)+"_"+["stay","recover","bounded_failure","invalid_counterfactual"];
    append(ids(1),stay,"matched safe stationary continuation",k);
    append(ids(2),recover,"matched safe recovery",k);
    boundedStatus = "no_failure_found";
    boundedReason = string(failure.failureReason);
    if failure.safetyFailure
        assert(~failure.lastStepInfo.actionWasClipped && ~failure.lastStepInfo.invalidNumericState);
        append(ids(3),failure,"genuine bounded safety failure",k);
        boundedStatus = "genuine_bounded";
    else
        ids(3) = "";
    end
    [~,~,~,injected] = stepPandaTrackingEnv(nan(7,1),prefix,robot,cfg,skip);
    assert(injected.safetyFailure && injected.failureReason=="invalid_numeric_state");
    append(ids(4),injected,"injected invalid action; counterfactual",k);
    candidates = {stay,recover,failure,injected};
    for a = 1:numel(candidates)
        other = candidates{a};
        assert(isequaln(other.qHistory(1:k+1,:),prefix.qHistory(1:k+1,:)) && ...
            isequaln(other.targetHistory(1:k+1,:),prefix.targetHistory(1:k+1,:)) && ...
            isequaln(other.rewardHistory(1:k),prefix.rewardHistory(1:k)) && ...
            isequaln(other.appliedActionHistory(1:k,:),prefix.appliedActionHistory(1:k,:)) && ...
            isequaln(other.finalWindowViolationHistory(1:k+1),prefix.finalWindowViolationHistory(1:k+1)));
    end
    assert(isequal(stay.targetHistory(k+2,:),failure.targetHistory(k+2,:)));
    branch(end+1,:) = {k,"prepared_nominal",ids(1),ids(2),ids(3),ids(4),boundedStatus, ...
        boundedReason,1000*prefix.trackingDistanceHistory(k+1),action'}; %#ok<AGROW>
end
% Archived invalid action at the nominal reset is an additional step-1 diagnostic.
x = fromArchive(archive,"Safety override at step 1");
append("reset_invalid",x,"archived injected invalid action; counterfactual",0);
branch(end+1,:) = {0,"ordinary_nominal","stationary10","accurate","","reset_invalid", ...
    "not_attempted","none",0,nan(1,7)};
runs = vertcat(c{:});
branches = cell2table(branch,'VariableNames',["DecisionStep","Condition","ContinueID","RecoverID", ...
    "BoundedID","CounterfactualID","BoundedStatus","BoundedReason","DecisionErrorMM","BoundedAction"]);

    function append(id,log,source,k)
        c{end+1,1} = struct("ID",id,"Log",log,"Source",source, ...
            "Condition","decision"+string(k),"RecoveryStart",k);
    end
end

function E = fromLog(id,group,L,source,condition,seed,recoveryStart,def,cfg)
n = L.stepCount;
assert(L.isDone && (n==cfg.maxSteps || L.safetyFailure));
E = blank(id,group,"Panda",source,condition,seed,1000*L.targetSpeed,recoveryStart);
E.Error = L.trackingDistanceHistory(1:n+1);
E.Action = L.appliedActionHistory(1:n,:);
E.RawAction = L.rawActionHistory(1:n,:);
E.Reward = L.rewardHistory(1:n);
E.Success = logical(L.taskSuccess);
E.Hard = logical(L.safetyFailure);
E.Reason = string(L.failureReason);
E.Log = L;
if ~isempty(def)
    E.DesiredAlongMM = def.AlongMM{1};
    E.DesiredLateralMM = def.LateralMM{1};
end
assert(abs(E.Error(1))<1e-12 && all(isfinite(E.Error)) && all(E.Error>=0));
assert(all(isfinite(E.Action),"all"));
safeSteps = 1:n-E.Hard;
assert(all(abs(E.Action)<=cfg.maxIncrement+1e-12,"all"));
assert(all(abs(E.RawAction(safeSteps,:))<=cfg.maxIncrement+1e-12,"all"));
assert(~any(L.actionClippedHistory(safeSteps)));
assert(~any(L.safetyFailureHistory(safeSteps) | L.selfCollisionHistory(safeSteps) | ...
    L.jointLimitViolationHistory(safeSteps) | L.tcpWorkspaceViolationHistory(safeSteps) | ...
    L.invalidNumericHistory(safeSteps)));
q = L.qHistory(1:n+1,:);
assert(all(q>=cfg.jointLimits.lower'-1e-12 & q<=cfg.jointLimits.upper'+1e-12,"all"));
tcp = L.tcpHistory(1:n+1,:);
target = L.targetHistory(1:n+1,:);
assert(all(tcp>=cfg.box(:,1)'-1e-12 & tcp<=cfg.box(:,2)'+1e-12,"all"));
assert(all(target>=cfg.box(:,1)'-1e-12 & target<=cfg.box(:,2)'+1e-12,"all"));
assert(all(abs(diff(target(1:numel(safeSteps)+1,:),1,1)-cfg.dt*L.targetVelocity')<1e-12,"all"));
end

function e = blank(id,group,level,source,condition,seed,speed,recoveryStart)
e = struct("ID",id,"Group",group,"Level",level,"Source",source,"Condition",condition, ...
    "Seed",seed,"SpeedMMs",speed,"RecoveryStart",recoveryStart,"Error",[],"Action",[], ...
    "RawAction",[],"Reward",[],"Success",false,"Hard",false,"Reason","", ...
    "DesiredAlongMM",[],"DesiredLateralMM",[],"Log",[]);
end

function reason = outcome(success)
reason = "tracking_failure";
if success
    reason = "none";
end
end
