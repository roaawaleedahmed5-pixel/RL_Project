function [parts,rewards,variants,weight] = experiment3Rewards(E,cfg,options)
% Evaluate each variant on one executed trajectory with the original hard override.
d = E.Error(:);
n = numel(d)-1;
prev = d(1:n);
next = d(2:end);
rawTracking = cfg.reward.trackingWeight*exp(-(next/cfg.posTol).^2);
rawTolerance = cfg.reward.toleranceBonus*double(next<=cfg.posTol);
rawMovement = -cfg.reward.actionWeight*mean((E.Action/cfg.maxIncrement).^2,2);
rawProgress = (prev-next)/cfg.posTol;
rawOutside = -max(0,(next-cfg.posTol)/cfg.posTol);
hard = false(n,1);
hard(end) = E.Hard;
terminal = zeros(n,1);
safety = zeros(n,1);
if E.Hard
    safety(end) = cfg.reward.safetyFailurePenalty;
elseif E.Success
    terminal(end) = cfg.reward.terminalSuccessBonus;
else
    terminal(end) = cfg.reward.terminalTrackingFailurePenalty;
end
included = [rawTracking rawTolerance rawMovement rawProgress rawOutside];
included(hard,:) = 0;
base = sum(included(:,1:3),2)+terminal+safety;
weight = [0 options.weights options.weights]';
variants = ["R0" repmat("R1",1,numel(options.weights)) repmat("R2",1,numel(options.weights))]';
progressCols = included(:,4)*weight';
progressCols(:,variants~="R1") = 0;
outsideCols = included(:,5)*weight';
outsideCols(:,variants~="R2") = 0;
rewards = base+progressCols+outsideCols;
parts = table(rawTracking,rawTolerance,rawMovement,rawProgress,rawOutside, ...
    included(:,1),included(:,2),included(:,3),included(:,4),included(:,5),terminal,safety, ...
    'VariableNames',["RawTracking","RawTolerance","RawMovement","RawProgressPerWeight", ...
    "RawOutsidePerWeight","IncludedTracking","IncludedTolerance","IncludedMovement", ...
    "IncludedProgressPerWeight","IncludedOutsidePerWeight","IncludedTerminal","IncludedSafety"]);
assert(all(rewards(:,weight==0)==base,"all"));
assert(all(rewards(next<=cfg.posTol,variants=="R2")==base(next<=cfg.posTol),"all"));
if E.Hard
    assert(all(rewards(end,:)==cfg.reward.safetyFailurePenalty));
    assert(all(included(end,:)==0) && terminal(end)==0);
end
if E.Level=="Panda"
    assert(max(abs(base-E.Reward))<1e-10);
end
lastOrdinaryError = d(end-E.Hard);
assert(abs(sum(included(:,4))-(d(1)-lastOrdinaryError)/cfg.posTol)<1e-10);
end
