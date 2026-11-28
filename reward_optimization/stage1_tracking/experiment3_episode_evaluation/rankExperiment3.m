function [pairs,summary,skipped] = rankExperiment3(M,R,opt)
% Specify desired comparisons before examining any reward values.
% Conditions, outcomes and engineering premises are checked on the trajectories.
templates = {
    "accuracy_vs_poor","engineering","accurate","hold60",true
    "accuracy_vs_poor","engineering","accurate","stationary10",false
    "accuracy_vs_poor","engineering","hold5","parallel60",false
    "success_vs_failure","task","hold15","hold60",true
    "success_vs_failure","task","fast","failed_recovery",true
    "success_vs_failure","task","accurate","excellent_late_loss",true
    "recovery_vs_growth","engineering","fast","growth",false
    "recovery_vs_growth","engineering","large_recovery","stationary10",false
    "faster_recovery","engineering","fast","gradual",true
    "small_vs_large_error","engineering","hold10","hold40",false
    "small_vs_large_error","engineering","hold5","hold100",false
    "small_vs_large_error","engineering","hold15","hold60",true
    "efficient_vs_aggressive","engineering","accurate","aggressive",false
    "efficient_vs_aggressive","engineering","hold5","osc_inside",false
    "final_window_priority","task","poor_early_success","excellent_late_loss",true
    "final_window_priority","task","poor_early_success","brief_violation",true
    "final_window_priority","task","hold15","brief_violation",true
    "final_window_priority","task","hold15","excellent_late_loss",true
    "final_window_priority","task","hold19","sustained_violation",false
};
rows = cell(0,13);
skipRows = cell(0,6);
for level = ["Synthetic","Panda"]
    suffixes = "";
    if level=="Panda"
        suffixes = ["" "_s"+string(opt.seeds)];
    end
    for suffix = suffixes
        for row = 1:size(templates,1)
            recipe = templates(row,:);
            if suffix~="" && ~recipe{5}
                continue
            end
            kind = recipe{1};
            tier = recipe{2};
            idP = recipe{3}+suffix;
            idQ = recipe{4}+suffix;
            P = M(M.Level==level & M.ID==idP,:);
            Q = M(M.Level==level & M.ID==idQ,:);
            reason = checkPremise(P,Q,kind,tier,level);
            if reason~=""
                skipRows(end+1,:) = {level,suffix,kind,idP,idQ,reason}; %#ok<AGROW>
                continue
            end
            rp = R(R.Level==level & R.ID==idP,:);
            rq = R(R.Level==level & R.ID==idQ,:);
            assert(isequal(rp(:,["Variant","Weight","Gamma"]),rq(:,["Variant","Weight","Gamma"])));
            for j = 1:height(rp)
                margin = rp.Return(j)-rq.Return(j);
                verdict = "tie";
                if margin>opt.rankingEpsilon
                    verdict = "satisfied";
                elseif margin<-opt.rankingEpsilon
                    verdict = "violation";
                end
                rows(end+1,:) = {level,P.Condition,kind,tier,idP,idQ,rp.Variant(j), ...
                    rp.Weight(j),rp.Gamma(j),rp.Return(j),rq.Return(j),margin,verdict}; %#ok<AGROW>
            end
        end
    end
end
pairs = cell2table(rows,'VariableNames',["Level","Condition","Comparison","Priority", ...
    "PreferredID","OtherID","Variant","Weight","Gamma","PreferredReturn","OtherReturn","Margin","Verdict"]);
skipped = cell2table(skipRows,'VariableNames',["Level","Suffix","Comparison","PreferredID","OtherID","Reason"]);
rows = cell(0,15);
kindNames = unique(pairs.Comparison,"stable")';
for level = ["Synthetic","Panda"]
    for kind = [kindNames,"all_task","all_engineering","all"]
        switch kind
            case "all_task"
                selected = pairs.Priority=="task";
            case "all_engineering"
                selected = pairs.Priority=="engineering";
            case "all"
                selected = true(height(pairs),1);
            otherwise
                selected = pairs.Comparison==kind;
        end
        Z = pairs(pairs.Level==level & selected,:);
        if isempty(Z)
            continue
        end
        model = unique(Z(:,["Variant","Weight","Gamma"]),"stable");
        for j = 1:height(model)
            G = Z(Z.Variant==model.Variant(j) & Z.Weight==model.Weight(j) & ...
                Z.Gamma==model.Gamma(j),:);
            wins = nnz(G.Verdict=="satisfied");
            ties = nnz(G.Verdict=="tie");
            losses = nnz(G.Verdict=="violation");
            worst = NaN;
            if losses>0
                worst = min(G.Margin);
            end
            [minimum,k] = min(G.Margin);
            rows(end+1,:) = {level,kind,model.Variant(j),model.Weight(j),model.Gamma(j), ...
                height(G),wins,100*wins/height(G),ties,losses,worst, ...
                mean(G.Margin),minimum,G.PreferredID(k),G.OtherID(k)}; %#ok<AGROW>
        end
    end
end
summary = cell2table(rows,'VariableNames',["Level","Comparison","Variant","Weight","Gamma", ...
    "Pairs","Satisfied","SatisfiedPct","Ties","Violations","WorstViolationMargin", ...
    "MeanMargin","MinimumMargin","MinimumPreferredID","MinimumOtherID"]);
end

function reason = checkPremise(P,Q,kind,tier,level)
reason = "";
if isempty(P) || isempty(Q)
    reason = "scenario_missing_or_rejected";
    return
end
assert(isscalar(P.Steps) && isscalar(Q.Steps));
if P.Condition~=Q.Condition || (level=="Panda" && ...
        (~isequal(P.InitialQ,Q.InitialQ) || abs(P.SpeedMMs-Q.SpeedMMs)>1e-12))
    reason = "different_initial_conditions";
elseif tier=="task" && (~P.Success || Q.Success)
    reason = "task_success_contrast_not_achieved";
elseif ismember(kind,["accuracy_vs_poor","small_vs_large_error"]) && P.MeanMM>=Q.MeanMM
    reason = "expected_error_order_not_achieved";
elseif kind=="recovery_vs_growth" && (~P.Success || Q.Success || ~isfinite(P.RecoveryTimeS))
    reason = "recovery_contrast_not_achieved";
elseif kind=="faster_recovery" && (~P.Success || ~Q.Success || ...
        ~(P.RecoveryTimeS<Q.RecoveryTimeS) || abs(P.MaxMM-Q.MaxMM)>0.2)
    reason = "matched_faster_recovery_not_achieved";
elseif kind=="efficient_vs_aggressive" && level=="Panda" && ...
        (~P.Success || ~Q.Success || ~(P.ActionDiffSumRad2<Q.ActionDiffSumRad2))
    reason = "measured_efficiency_contrast_not_achieved";
elseif kind=="efficient_vs_aggressive" && level=="Synthetic"
    reason = "synthetic_profiles_omit_movements";
end
end
