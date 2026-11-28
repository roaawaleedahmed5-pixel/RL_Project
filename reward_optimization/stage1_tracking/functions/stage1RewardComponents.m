function c = stage1RewardComponents(dPrevious,dCurrent,appliedAction,cfg,wp,wo,safetyFailure,terminalReward)
%STAGE1REWARDCOMPONENTS Evaluate R0, R1, and R2 without changing the environment.

arguments
    dPrevious (1,1) double {mustBeFinite,mustBeNonnegative}
    dCurrent (1,1) double {mustBeFinite,mustBeNonnegative}
    appliedAction (7,1) double {mustBeFinite}
    cfg (1,1) struct
    wp (1,1) double {mustBeFinite,mustBeNonnegative}
    wo (1,1) double {mustBeFinite,mustBeNonnegative}
    safetyFailure (1,1) logical
    terminalReward (1,1) double {mustBeFinite}
end

c = struct("tracking",0,"tolerance",0,"movement",0, ...
    "improvement",0,"outside",0,"terminal",0,"safety",0);

if safetyFailure
    c.safety = cfg.reward.safetyFailurePenalty;
else
    c.tracking = cfg.reward.trackingWeight * ...
        exp(-(dCurrent/cfg.posTol)^2);
    c.tolerance = cfg.reward.toleranceBonus * ...
        double(dCurrent <= cfg.posTol);
    c.movement = -cfg.reward.actionWeight * ...
        mean((appliedAction/cfg.maxIncrement).^2);
    c.improvement = wp * ...
        (dPrevious-dCurrent)/cfg.posTol;
    c.outside = -wo * ...
        max(0,(dCurrent-cfg.posTol)/cfg.posTol);
    c.terminal = terminalReward;
end

c.R0 = c.tracking+c.tolerance+c.movement+c.terminal+c.safety;
c.R1 = c.R0+c.improvement;
c.R2 = c.R0+c.outside;
end
