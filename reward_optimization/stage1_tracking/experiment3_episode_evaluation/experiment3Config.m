function opt = experiment3Config()
opt.weights = [0 .010 .015 .020 .025 .10];
opt.promising = opt.weights(2:5);
opt.gammas = [.99 .995 .999 1];
opt.primaryGamma = .99;
opt.displayWeight = .025;
opt.seeds = [46740 46741];
opt.safetyDecisions = [20 160 330]; % executed steps before branching
opt.feedbackGain = 1;
opt.damping = 1e-4;
opt.rankingEpsilon = 1e-10;
end
