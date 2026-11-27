
function env = createPandaTrackingEnv(cfg,resetMode,resetSeed)
%CREATEPANDATRACKINGENV Build the Panda rlFunctionEnv.

%% 1. Default settings

if nargin < 1 || isempty(cfg)
    cfg = frankaTrackingConfig();
end

if nargin < 2 || isempty(resetMode)
    resetMode = "sampled";
end

if nargin < 3 || isempty(resetSeed)
    resetSeed = cfg.reset.sampleSeed;
end

resetMode = lower(string(resetMode));

assert(isscalar(resetMode) && ...
    any(resetMode == ["sampled","nominal"]));

assert(isscalar(resetSeed) && ...
    isfinite(resetSeed) && ...
    resetSeed >= 0 && ...
    resetSeed == floor(resetSeed));

assert(cfg.observation.dimension == 15);
assert(cfg.action.dimension == 7);

%% 2. Load the Panda

robot = loadrobot("frankaEmikaPanda", ...
    "DataFormat","column");

%% 3. Construct the validated TCP model

robotTCP = copy(robot);

flangeBody = getBody(robotTCP,"panda_link8");

addFrame(flangeBody, ...
    "panda_tcp", ...
    "panda_link8", ...
    cfg.T_F_TCP);

%% 4. Collision exclusions

skipPairs = pandaCollisionSkipPairs(robot);

%% 5. Observation specification

obsInfo = rlNumericSpec( ...
    [cfg.observation.dimension 1]);

obsInfo.Name = "Panda Tracking Observation";

obsInfo.Description = ...
    strjoin(cfg.observation.order,", ");

%% 6. Action specification

actInfo = rlNumericSpec( ...
    [cfg.action.dimension 1]);

actInfo.Name = "Panda Joint Increments";

actInfo.Description = ...
    "Seven joint-angle increments in radians.";

actInfo.LowerLimit = cfg.action.lower(:);

actInfo.UpperLimit = cfg.action.upper(:);

%% 7. Independent reset random stream

resetStream = RandStream( ...
    "mt19937ar","Seed",resetSeed);

%% 8. Connect the existing environment functions

resetFcn = @() resetPandaTrackingEnv( ...
    robot, ...
    robotTCP, ...
    cfg, ...
    resetMode, ...
    resetStream, ...
    skipPairs);

stepFcn = @(action,Info) stepPandaTrackingEnv( ...
    action, ...
    Info, ...
    robot, ...
    cfg, ...
    skipPairs);

%% 9. Create the RL environment

env = rlFunctionEnv( ...
    obsInfo, ...
    actInfo, ...
    stepFcn, ...
    resetFcn);

fprintf("\n");
fprintf("====================================\n");
fprintf("PANDA RL ENVIRONMENT CREATED\n");
fprintf("====================================\n");

fprintf("Environment class: %s\n",class(env));

fprintf("Observation dimension: %d\n", ...
    cfg.observation.dimension);

fprintf("Action dimension: %d\n", ...
    cfg.action.dimension);

fprintf("Action increment limits: +/- %.4f rad\n", ...
    cfg.maxIncrement);

fprintf("Reset mode: %s\n",resetMode);

fprintf("Reset seed: %d\n",resetSeed);

fprintf("Environment creation successful.\n");

end
