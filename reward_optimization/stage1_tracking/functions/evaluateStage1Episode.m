function result = evaluateStage1Episode(errorByState,actions,cfg,wp,wo,includeMovement)
%EVALUATESTAGE1EPISODE Evaluate a 400-step trajectory under all reward variants.

N = cfg.maxSteps;
assert(numel(errorByState)==N+1);
assert(size(actions,1)==N && size(actions,2)==7);
assert(errorByState(1)==0 && all(errorByState>=0));

previous = errorByState(1:N);
current = errorByState(2:N+1);
if ~includeMovement
    actions(:) = 0;
end

firstFinalIndex = N-cfg.finalAssessmentSteps+1;
finalErrors = errorByState(firstFinalIndex:N+1);
success = all(finalErrors <= cfg.posTol);
terminalReward = zeros(N,1);
terminalReward(end) = cfg.reward.terminalTrackingFailurePenalty;
if success
    terminalReward(end) = cfg.reward.terminalSuccessBonus;
end

componentNames = ["tracking","tolerance","movement","improvement","outside","terminal","safety"];
components = array2table(zeros(N,numel(componentNames)), ...
    'VariableNames',cellstr(componentNames));
rewards = zeros(N,3);

for i = 1:N
    c = stage1RewardComponents(previous(i),current(i),actions(i,:)', ...
        cfg,wp,wo,false,terminalReward(i));
    components{i,:} = [c.tracking,c.tolerance,c.movement, ...
        c.improvement,c.outside,c.terminal,c.safety];
    rewards(i,:) = [c.R0,c.R1,c.R2];
end
components.R0 = rewards(:,1);
components.R1 = rewards(:,2);
components.R2 = rewards(:,3);

result = struct();
result.success = success;
result.finalWindowErrors = finalErrors;
result.finalWindowMean = mean(finalErrors);
result.finalWindowMax = max(finalErrors);
result.components = components;
result.rewards = rewards;
result.undiscountedReturn = sum(rewards,1);
result.discountedReturn = zeros(4,3);
result.gamma = [0.99 0.995 0.999 1.0];
for j = 1:numel(result.gamma)
    discount = result.gamma(j).^(0:N-1)';
    result.discountedReturn(j,:) = sum(rewards.*discount,1);
end
result.includeMovement = includeMovement;
end
