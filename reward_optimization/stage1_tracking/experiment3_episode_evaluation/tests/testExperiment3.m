function tests = testExperiment3
tests = functiontests(localfunctions);
end

function testOriginalHelperEquivalence(testCase)
cfg = frankaTrackingConfig();
opt = experiment3Config();
e = struct("Error",[0;.035;.015;.019],"Action",[zeros(2,7);.001*ones(1,7)], ...
    "Hard",false,"Success",true,"Level","Synthetic");
[p,r,v,w] = experiment3Rewards(e,cfg,opt);
for k = 1:3
    original = stage1RewardComponents(e.Error(k),e.Error(k+1),e.Action(k,:)', ...
        cfg,.025,.025,false,p.IncludedTerminal(k));
    verifyEqual(testCase,r(k,[1 find(v=="R1" & w==.025) find(v=="R2" & w==.025)]), ...
        [original.R0 original.R1 original.R2],'AbsTol',1e-14);
end
verifyEqual(testCase,sum(p.IncludedProgressPerWeight),-.019/.020,'AbsTol',1e-14);
end

function testHardOverrideAndExecutedLength(testCase)
cfg = frankaTrackingConfig();
opt = experiment3Config();
e = struct("Error",[0;.025;.080],"Action",zeros(2,7), ...
    "Hard",true,"Success",false,"Level","Synthetic");
[p,r] = experiment3Rewards(e,cfg,opt);
verifyEqual(testCase,r(end,:),-25*ones(1,size(r,2)));
verifyNotEqual(testCase,p.RawProgressPerWeight(end),0);
verifyEqual(testCase,p.IncludedProgressPerWeight(end),0);
verifyEqual(testCase,sum(p.IncludedProgressPerWeight),-.025/.020,'AbsTol',1e-14);
verifyEqual(testCase,p.IncludedTerminal,zeros(2,1));
end
