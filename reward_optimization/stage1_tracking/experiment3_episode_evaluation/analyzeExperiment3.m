function [metrics,returns,transitions,safety,coverage] = analyzeExperiment3(E,branches,stage,cfg,opt)
M = cell(numel(E),1);
V = cell(numel(E),1);
X = cell(numel(E),1);
for i = 1:numel(E)
    e = E(i);
    n = numel(e.Error)-1;
    d = e.Error(:);
    next = d(2:end);
    start = cfg.maxSteps-cfg.finalAssessmentSteps;
    finalWindow = d(start+1:end);
    finishedWindow = numel(finalWindow)==cfg.finalAssessmentSteps+1 && ~e.Hard;
    assert(e.Success== (finishedWindow && all(finalWindow<=cfg.posTol)));
    recoveryStep = NaN;
    if isfinite(e.RecoveryStart)
        states = (0:n)';
        firstOutside = find(states>=e.RecoveryStart & d>cfg.posTol,1);
        if ~isempty(firstOutside)
            reentry = find(states>states(firstOutside) & d<=cfg.posTol,1);
            if ~isempty(reentry) && ~(e.Hard && reentry==n+1)
                recoveryStep = states(reentry);
            end
        end
    end
    increment = abs(e.Action);
    finalMax = NaN;
    if ~isempty(finalWindow)
        finalMax = max(finalWindow);
    end
    meanAction = NaN;
    maxAction = NaN;
    smoothness = NaN;
    if e.Level=="Panda"
        meanAction = mean(increment,"all");
        maxAction = max(increment,[],"all");
        smoothness = sum(diff(e.Action,1,1).^2,"all");
    end
    requested = hypot(e.DesiredAlongMM,e.DesiredLateralMM);
    requestPeak = NaN;
    requestFinal = NaN;
    trackingFit = NaN;
    if ~isempty(requested)
        requestPeak = max(requested);
        requestFinal = requested(end);
        trackingFit = max(abs(1000*d-requested(1:n+1)));
    end
    initialQ = nan(1,7);
    alongError = nan(n,1);
    lateralError = nan(n,1);
    if ~isempty(e.Log)
        initialQ = e.Log.qHistory(1,:);
        signed = e.Log.trackingErrorHistory(2:n+1,:);
        alongError = 1000*signed*e.Log.targetDirection(:);
        lateralError = sqrt(max(0,(1000*next).^2-alongError.^2));
    end
    M{i} = struct("ID",string(e.ID),"Group",string(e.Group),"Level",string(e.Level), ...
        "Source",string(e.Source),"Condition",string(e.Condition), ...
        "Seed",e.Seed,"SpeedMMs",e.SpeedMMs,"InitialQ",initialQ, ...
        "Success",e.Success,"Hard",e.Hard,"Reason",e.Reason,"Steps",n,"DurationS",n*cfg.dt, ...
        "MeanMM",1000*mean(next),"RmsMM",1000*sqrt(mean(next.^2)), ...
        "MaxMM",1000*max(next),"FinalMM",1000*d(end),"FinalWindowMeanMM",1000*mean(finalWindow), ...
        "FinalWindowMaxMM",1000*finalMax,"FinalSamplesObserved",numel(finalWindow), ...
        "FinalWindowComplete",finishedWindow,"WithinPercent",100*mean(next<=cfg.posTol), ...
        "FinalWithinPercent",100*mean(finalWindow<=cfg.posTol), ...
        "RecoveryStartStep",e.RecoveryStart,"RecoveryStep",recoveryStep, ...
        "RecoveryTimeS",(recoveryStep-e.RecoveryStart)*cfg.dt, ...
        "IntegratedErrorM_s",cfg.dt*sum(next), ...
        "IntegratedOutsideM_s",cfg.dt*sum(max(0,next-cfg.posTol)), ...
        "MeanAbsActionRad",meanAction,"MaxAbsActionRad",maxAction,"ActionDiffSumRad2",smoothness, ...
        "RequestedPeakMM",requestPeak,"RequestedFinalMM",requestFinal,"MaxProfileDeviationMM",trackingFit);
    [P,R,variants,weight] = experiment3Rewards(e,cfg,opt);
    exponents = (0:n-1)';
    discount = opt.gammas.^exponents;
    assert(size(discount,1)==n);
    ordinaryN = n-double(e.Hard);
    if ordinaryN>0
        g = opt.gammas;
        interior = d(2:ordinaryN)'*discount(1:ordinaryN-1,:);
        byParts = (d(1)-(1-g).*interior-g.^(ordinaryN-1)*d(ordinaryN+1))/cfg.posTol;
        assert(max(abs(discount'*P.IncludedProgressPerWeight-byParts'))<1e-10);
    end
    baseParts = P{:,["IncludedTracking","IncludedTolerance","IncludedMovement", ...
        "IncludedProgressPerWeight","IncludedOutsidePerWeight","IncludedTerminal","IncludedSafety"]};
    v = cell(numel(opt.gammas)*numel(weight),1);
    row = 0;
    for j = 1:numel(weight)
        selected = baseParts;
        selected(:,4) = selected(:,4)*(double(variants(j)=="R1")*weight(j));
        selected(:,5) = selected(:,5)*(double(variants(j)=="R2")*weight(j));
        assert(max(abs(sum(selected,2)-R(:,j)))<1e-10);
        for g = 1:numel(opt.gammas)
            row = row+1;
            factor = discount(:,g);
            weighted = factor'*selected;
            total = factor'*R(:,j);
            assert(abs(sum(weighted)-total)<1e-10);
            v{row} = {e.ID,e.Group,e.Level,e.Success,e.Hard,variants(j),weight(j), ...
                opt.gammas(g),sum(R(:,j)),total,weighted(1),weighted(2),weighted(3), ...
                weighted(4),weighted(5),weighted(6),weighted(7)};
        end
    end
    V{i} = vertcat(v{:});
    step = (1:n)';
    X{i} = struct("ID",e.ID,"Steps",step,"Components",P,"Rewards",R, ...
        "PreviousMM",1000*d(1:end-1),"NextMM",1000*next,"SignedAlongMM",alongError, ...
        "OffAxisMM",lateralError,"Variants",variants,"Weights",weight);
end
metrics = struct2table(vertcat(M{:}));
returns = cell2table(vertcat(V{:}),'VariableNames',["ID","Group","Level","Success", ...
    "Hard","Variant","Weight","Gamma","UndiscountedReturn","Return","Tracking","Tolerance", ...
    "Movement","Progress","Outside","Terminal","Safety"]);
transitions = vertcat(X{:});
safety = summarizeSafety(branches,transitions,metrics,opt);

% Reuse measured Experiment 2 thresholds. Evaluate .020 analytically from
% these same rows, including strict sign at the experiment's stated epsilon.
folder = fullfile(stage,"experiment2_corrective_actions","results","data");
old = readtable(fullfile(folder,"valid_actions.csv"),"TextType","string");
old = old(logical(old.Corrective) & logical(old.PrimaryComparison),:);
prior = readtable(fullfile(folder,"weight_sweep.csv"),"TextType","string");
rows = cell(0,8);
for variant = ["R1","R2"]
    slope = old.DeltaProgress;
    if variant=="R2"
        slope = old.DeltaOutside;
    end
    for w = opt.weights
        wins = old.AdvantageR0+w*slope > 1e-12;
        small = old.Action=="small";
        medium = old.Action=="medium";
        large = old.Action=="large";
        allNamed = all(wins(small|medium|large));
        oldRow = prior(prior.Variant==variant & prior.Group=="all" & prior.Weight==w,:);
        if ~isempty(oldRow)
            assert(abs(oldRow.CorrectivePositivePct-100*mean(wins))<1e-10);
        end
        rows(end+1,:) = {variant,w,100*mean(wins),100*mean(wins(small)), ...
            100*mean(wins(medium)),100*mean(wins(large)),allNamed,all(wins)}; %#ok<AGROW>
    end
end
coverage = cell2table(rows,'VariableNames',["Variant","Weight","AllPct","SmallPct", ...
    "MediumPct","LargePct","AllNamedPreferred","AllProbesPreferred"]);
end

function safety = summarizeSafety(branches,X,M,opt)
rows = cell(0,17);
for i = 1:height(branches)
    b = branches(i,:);
    movingPoor = "";
    if b.DecisionStep==0
        movingPoor = "parallel60"; % same nominal reset, then sustained lateral offset
    end
    ids = [b.ContinueID,b.RecoverID,b.BoundedID,b.CounterfactualID,movingPoor];
    found = ids~="";
    Nx = numel(X(1).Weights);
    ret = nan(Nx,numel(opt.gammas),numel(ids));
    success = false(size(ids));
    for j = find(found)
        x = X(string({X.ID})==ids(j) & strcmp(M.Level,"Panda")');
        m = M(M.ID==ids(j) & M.Level=="Panda",:);
        count = size(x.Rewards,1)-b.DecisionStep;
        remaining = x.Rewards(b.DecisionStep+1:end,:);
        exponents = (0:count-1)';
        discount = opt.gammas.^exponents;
        ret(:,:,j) = remaining'*discount;
        success(j) = m.Success;
    end
    y = X(1);
    for j = 1:Nx
        for g = 1:numel(opt.gammas)
            r = reshape(ret(j,g,:),1,numel(ids));
            rows(end+1,:) = {b.DecisionStep,b.DecisionErrorMM,y.Variants(j),y.Weights(j), ...
                opt.gammas(g),r(1),r(2),r(3),r(4),r(3)-r(1),r(3)-r(2),r(4)-r(1), ...
                r(4)-r(2),success(2),b.BoundedStatus,r(5),r(4)-r(5)}; %#ok<AGROW>
        end
    end
end
safety = cell2table(rows,'VariableNames',["DecisionStep","DecisionErrorMM","Variant","Weight", ...
    "Gamma","SafeContinuation","SafeRecovery","BoundedFailure","InvalidCounterfactual", ...
    "BoundedMinusContinuation","BoundedMinusRecovery","InvalidMinusContinuation", ...
    "InvalidMinusRecovery","RecoverySuccess","BoundedStatus","SafeMovingPoorAtReset", ...
    "InvalidMinusMovingPoorAtReset"]);
end
