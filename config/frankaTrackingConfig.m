
function cfg = frankaTrackingConfig()
%FRANKATRACKINGCONFIG Configuration for Panda moving-target tracking.

cfg.version = "P02B-v1";
cfg.task = "moving";
cfg.measurementFrame = "fingertip_center_tcp";

%% Simulation settings
cfg.dt = 0.05;
cfg.maxSteps = 400;
cfg.duration = cfg.dt*cfg.maxSteps;

cfg.maxIncrement = 0.01;
cfg.posTol = 0.02;
cfg.finalAssessmentTime = 5;
cfg.finalAssessmentSteps = round(cfg.finalAssessmentTime/cfg.dt);

cfg.box = [0.30 0.65;
          -0.30 0.30;
           0.15 0.60];

%% Robot and validated TCP
cfg.qReady = [0; -0.785; 0; -2.356; 0; 1.571; 0.785];

cfg.fingerPositionEach = 0.02;
cfg.qReadyFull = [cfg.qReady;
                  cfg.fingerPositionEach;
                  cfg.fingerPositionEach];

%% Arm joint limits (from Franka Panda model)
cfg.jointLimits.lower = [ ...
    -2.8973;
    -1.7628;
    -2.8973;
    -3.0718;
    -2.8973;
    -0.0175;
    -2.8973];

cfg.jointLimits.upper = [ ...
     2.8973;
     1.7628;
     2.8973;
    -0.0698;
     2.8973;
     3.7525;
     2.8973];


cfg.T_F_TCP = [ ...
    cos(pi/4),  sin(pi/4), 0, 0; ...
   -sin(pi/4),  cos(pi/4), 0, 0; ...
    0,          0,         1, 0.1034; ...
    0,          0,         0, 1];

%% Nominal target
cfg.target.startRule = "tcp_at_reset";
cfg.target.direction = [1;1;-1]/sqrt(3);
cfg.target.nominalSpeed = 0.01;

cfg.target.nominalVelocity = ...
    cfg.target.nominalSpeed*cfg.target.direction;

cfg.target.nominalLineLength = ...
    cfg.target.nominalSpeed*cfg.duration;

%% Reset configuration
% Deterministic nominal reset
cfg.reset.nominal.q = cfg.qReady;
cfg.reset.nominal.speed = cfg.target.nominalSpeed;
cfg.reset.nominal.direction = cfg.target.direction;

% Randomized reset distribution
cfg.reset.full.armHalfRange = 0.05*ones(7,1);
cfg.reset.full.speedRange = [0.006 0.010];
cfg.reset.full.direction = cfg.target.direction;

cfg.reset.full.maxSamplingAttempts = 1000;
cfg.reset.full.sigmaMinFloor = 0.10;
cfg.reset.full.conditionCeiling = 20;

cfg.reset.sampleSeed = 46402;
cfg.reset.validationCount = 20;
cfg.reset.distinctTolerance = 1e-6;

%% Observation: 15 dimensions
% [normalized q(7); signed error(3);
%  target velocity(3); episode phase(1); history flag(1)]

cfg.observation.dimension = 15;

cfg.observation.order = [ ...
    "q1"; "q2"; "q3"; "q4"; "q5"; "q6"; "q7"; ...
    "error_x"; "error_y"; "error_z"; ...
    "velocity_x"; "velocity_y"; "velocity_z"; ...
    "episode_phase"; "final_window_violation"];

cfg.observation.velocityScale = 0.01;
cfg.observation.errorScale = cfg.posTol;
cfg.observation.phaseScale = cfg.maxSteps;

%% Action
cfg.action.dimension = 7;
cfg.action.lower = -cfg.maxIncrement*ones(7,1);
cfg.action.upper =  cfg.maxIncrement*ones(7,1);
cfg.action.clipRawAction = true;

%% Reward: provisional Progress 1 coefficients
cfg.reward.trackingWeight = 1.0;
cfg.reward.toleranceBonus = 0.25;
cfg.reward.actionWeight = 0.01;

cfg.reward.safetyFailurePenalty = -25;
cfg.reward.terminalSuccessBonus = 25;
cfg.reward.terminalTrackingFailurePenalty = -10;

%% Success, failure and termination
cfg.success.rule = "all_final_window_errors_within_tolerance";

cfg.failure.jointLimit = true;
cfg.failure.selfCollision = true;
cfg.failure.invalidNumericState = true;
cfg.failure.tcpOutsideWorkspace = true;

cfg.termination.onTrackingError = false;
cfg.termination.onSafetyFailure = true;
cfg.termination.onMaxSteps = true;

%% Future training settings (not used in Progress 2 reset)
cfg.trainingBudgetSteps = 300000;
cfg.numEvalCases = 30;
cfg.trainSeed = 46401;
cfg.evalSeed = 46430;

cfg.network.hiddenUnits = 128;
cfg.network.numLayers = 2;

cfg.algorithms = ["SAC","TD3"];

end
