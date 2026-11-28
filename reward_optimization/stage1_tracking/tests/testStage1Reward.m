function tests = testStage1Reward
%TESTSTAGE1REWARD Focused acceptance checks for independent reward evaluation.
tests = functiontests(localfunctions);
end

function testZeroWeightsMatchOriginal(testCase)
cfg = frankaTrackingConfig();
action = zeros(7,1);
c0 = stage1RewardComponents(0.03,0.04,action,cfg,0,0,false,0);
c1 = stage1RewardComponents(0.03,0.04,action,cfg,0,0,false,0);
verifyEqual(testCase,c0.R0,c1.R1,"AbsTol",1e-14);
verifyEqual(testCase,c0.R0,c1.R2,"AbsTol",1e-14);
end

function testEachAdditionalWeightCanBeDisabled(testCase)
cfg = frankaTrackingConfig();
action = zeros(7,1);
noImprovement = stage1RewardComponents(0.06,0.05,action,cfg,0,0.1,false,0);
noOutsidePenalty = stage1RewardComponents(0.06,0.05,action,cfg,0.1,0,false,0);
verifyEqual(testCase,noImprovement.R1,noImprovement.R0,"AbsTol",1e-14);
verifyEqual(testCase,noOutsidePenalty.R2,noOutsidePenalty.R0,"AbsTol",1e-14);
end

function testImprovementSignsAndConstantError(testCase)
cfg = frankaTrackingConfig();
action = zeros(7,1);
recovered = stage1RewardComponents(0.04,0.03,action,cfg,0.1,0,false,0);
grown = stage1RewardComponents(0.03,0.04,action,cfg,0.1,0,false,0);
steady = stage1RewardComponents(0.03,0.03,action,cfg,0.1,0,false,0);
verifyGreaterThan(testCase,recovered.improvement,0);
verifyLessThan(testCase,grown.improvement,0);
verifyEqual(testCase,steady.improvement,0);
end

function testOutsidePenaltyBoundaryAndMonotonicity(testCase)
cfg = frankaTrackingConfig();
action = zeros(7,1);
inside = stage1RewardComponents(0,0.019,action,cfg,0,0.2,false,0);
boundary = stage1RewardComponents(0,0.020,action,cfg,0,0.2,false,0);
outside1 = stage1RewardComponents(0,0.021,action,cfg,0,0.2,false,0);
outside2 = stage1RewardComponents(0,0.040,action,cfg,0,0.2,false,0);
verifyEqual(testCase,inside.outside,0);
verifyEqual(testCase,boundary.outside,0);
verifyLessThan(testCase,outside1.outside,0);
verifyLessThan(testCase,outside2.outside,outside1.outside);
end

function testEqualImmediateRecoveryAdvantageOutsideTolerance(testCase)
cfg = frankaTrackingConfig();
action = zeros(7,1);
wp = 0.1;
wo = 0.1;
dPrevious = 0.060;
dCurrent = 0.059;
maintainR1 = stage1RewardComponents(dPrevious,dPrevious,action,cfg,wp,wo,false,0);
recoverR1 = stage1RewardComponents(dPrevious,dCurrent,action,cfg,wp,wo,false,0);
maintainR2 = stage1RewardComponents(dPrevious,dPrevious,action,cfg,wp,wo,false,0);
recoverR2 = stage1RewardComponents(dPrevious,dCurrent,action,cfg,wp,wo,false,0);
verifyEqual(testCase,recoverR1.R1-maintainR1.R1, ...
    recoverR2.R2-maintainR2.R2,"AbsTol",1e-14);
end

function testSafetyOverrideAndTerminalRewards(testCase)
cfg = frankaTrackingConfig();
action = zeros(7,1);
failure = stage1RewardComponents(0,0.1,action,cfg,2,2,true,25);
success = stage1RewardComponents(0,0,action,cfg,0,0,false,25);
verifyEqual(testCase,failure.R0,cfg.reward.safetyFailurePenalty);
verifyEqual(testCase,failure.R1,failure.R0);
verifyEqual(testCase,failure.R2,failure.R0);
verifyEqual(testCase,success.terminal,cfg.reward.terminalSuccessBonus);
verifyEqual(testCase,success.R0, ...
    success.tracking+success.tolerance+success.movement+cfg.reward.terminalSuccessBonus);
end

function testFinalAssessmentUsesAll101States(testCase)
cfg = frankaTrackingConfig();
errors = 0.01*ones(cfg.maxSteps+1,1);
errors(1)=0;
errors(cfg.maxSteps-cfg.finalAssessmentSteps)=0.03;
result = evaluateStage1Episode(errors,zeros(cfg.maxSteps,7),cfg,0.1,0.1,false);
verifyTrue(testCase,result.success);
verifyEqual(testCase,numel(result.finalWindowErrors),101);
errors(cfg.maxSteps-cfg.finalAssessmentSteps+1)=cfg.posTol+1e-6;
result = evaluateStage1Episode(errors,zeros(cfg.maxSteps,7),cfg,0.1,0.1,false);
verifyFalse(testCase,result.success);
end
