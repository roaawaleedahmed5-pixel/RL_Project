
%% STEP 02C.6 - HAND-CONSTRUCTED TRACKING SEQUENCES

clear;
clc;
close all;

%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

addpath(fullfile(projectRoot,"config"));
addpath(genpath(fullfile(projectRoot,"src")));

cfg = frankaTrackingConfig();

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

robotTCP = copy(robot);

flangeBody = getBody(robotTCP,"panda_link8");

addFrame(flangeBody,"panda_tcp", ...
    "panda_link8",cfg.T_F_TCP);

skipPairs = pandaCollisionSkipPairs(robot);

qGripper = cfg.fingerPositionEach*ones(2,1);

resultsDir = fullfile(projectRoot, ...
    "results","progress2","validation", ...
    "hand_constructed_sequences");

if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

N = cfg.maxSteps;

tState = (0:N)'*cfg.dt;
tAction = (1:N)'*cfg.dt;

%% 2. SEQUENCE A - ZERO ACTION

fprintf("\n====================================\n");
fprintf("SEQUENCE A - ZERO ACTION\n");
fprintf("====================================\n");

[obsA,LA] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

actionSequenceA = zeros(7,N);

for k = 1:N

    action = zeros(7,1);

    [obsA,rewardA,isDoneA,LA] = ...
        stepPandaTrackingEnv( ...
        action,LA,robot,cfg,skipPairs);

    if isDoneA && k < N
        error("Sequence A terminated unexpectedly.");
    end

end

%% 3. Validate zero-action behavior

firstFlagIndex = find( ...
    LA.finalWindowViolationHistory,1,"first");

firstFlagStep = firstFlagIndex-1;

assert(LA.stepCount==N);

assert(LA.finalWindowViolation);

assert(~LA.taskSuccess);

assert(~LA.safetyFailure);

assert(LA.failureReason=="tracking_failure");

assert(LA.finalWindowSampleCount == ...
    cfg.finalAssessmentSteps+1);

assert(LA.finalWindowMaxError>cfg.posTol);

assert(firstFlagStep == ...
    N-cfg.finalAssessmentSteps);

assert(LA.doneHistory(end));

assert(nnz(LA.doneHistory)==1);

assert(~any(LA.safetyFailureHistory));

fprintf("\nSequence A validation:\n");

fprintf("Episode steps: %d\n",LA.stepCount);

fprintf("First final-window violation: step %d\n", ...
    firstFlagStep);

fprintf("First violation time: %.2f s\n", ...
    firstFlagStep*cfg.dt);

fprintf("Final maximum tracking error: %.3f mm\n", ...
    1000*LA.finalWindowMaxError);

fprintf("Final assessment samples: %d\n", ...
    LA.finalWindowSampleCount);

fprintf("Episode return: %.6f\n",LA.episodeReturn);

fprintf("Terminal reward: %.6f\n", ...
    LA.rewardHistory(end));

fprintf("Task success: %d\n",LA.taskSuccess);

fprintf("Termination: %d\n",LA.isDone);

fprintf("PASS: Zero-action failure behavior.\n");

%% 4. SEQUENCE B - JACOBIAN TRACKING

fprintf("\n====================================\n");
fprintf("SEQUENCE B - JACOBIAN TRACKING\n");
fprintf("====================================\n");

[obsB,LB] = resetPandaTrackingEnv( ...
    robot,robotTCP,cfg,"nominal",[],skipPairs);

% Controller parameters
Kp = 4.0;
lambda = 1e-4;

actionSequenceB = nan(7,N);

controllerSaturationCount = 0;
maximumRequestedIncrement = 0;
maximumAppliedIncrement = 0;

for k = 1:N

    %% Current robot configuration

    qCurrent = LB.q;

    [TCurrent,~,~] = forwardKinematicsTCP( ...
        robot,qCurrent,cfg.T_F_TCP,qGripper);

    tcpCurrent = TCurrent(1:3,4);

    %% Current tracking error

    trackingError = LB.targetPosition-tcpCurrent;

    %% TCP position Jacobian

    JFull = geometricJacobian( ...
        robotTCP,[qCurrent;qGripper],"panda_tcp");

    % MATLAB geometric Jacobian:
    % rows 1:3 = angular velocity
    % rows 4:6 = linear velocity

    JPosition = JFull(4:6,1:7);

    %% Desired Cartesian velocity

    desiredVelocity = ...
        LB.targetVelocity + Kp*trackingError;

    %% Damped least-squares inverse

    qDot = JPosition' * ...
        ((JPosition*JPosition' + ...
        lambda^2*eye(3)) \ desiredVelocity);

    %% Convert joint velocity into increments

    rawAction = cfg.dt*qDot;

    assert(all(isfinite(rawAction)), ...
        "Nonfinite controller action detected.");

    maximumRequestedIncrement = max( ...
        maximumRequestedIncrement,max(abs(rawAction)));

    %% Respect the action limits before submission

    if any(rawAction < cfg.action.lower-1e-12 | ...
           rawAction > cfg.action.upper+1e-12)

        controllerSaturationCount = ...
            controllerSaturationCount+1;

    end

    action = min(max(rawAction,cfg.action.lower), ...
        cfg.action.upper);

    actionSequenceB(:,k) = action;

    maximumAppliedIncrement = max( ...
        maximumAppliedIncrement,max(abs(action)));

    %% Execute the actual environment transition

    [obsB,rewardB,isDoneB,LB] = ...
        stepPandaTrackingEnv( ...
        action,LB,robot,cfg,skipPairs);

    if isDoneB && k<N

        fprintf("\nUnexpected early termination at step %d\n",k);

        break;

    end

end

%% 5. Evaluate Sequence B

sequenceBCompleted = LB.stepCount==N;

sequenceBSuccess = ...
    sequenceBCompleted && ...
    LB.taskSuccess && ...
    ~LB.finalWindowViolation && ...
    ~LB.safetyFailure && ...
    LB.finalWindowMaxError<=cfg.posTol;

environmentClippingCount = nnz( ...
    LB.actionClippedHistory(1:LB.stepCount));

fprintf("\nSequence B results:\n");

fprintf("Completed steps: %d / %d\n",LB.stepCount,N);

fprintf("Maximum requested increment: %.8f rad\n", ...
    maximumRequestedIncrement);

fprintf("Maximum applied increment: %.8f rad\n", ...
    maximumAppliedIncrement);

fprintf("Controller-saturated steps: %d\n", ...
    controllerSaturationCount);

fprintf("Environment-clipped actions: %d\n", ...
    environmentClippingCount);

fprintf("Final maximum tracking error: %.3f mm\n", ...
    1000*LB.finalWindowMaxError);

fprintf("Final mean tracking error: %.3f mm\n", ...
    1000*LB.finalWindowMeanError);

fprintf("Final assessment samples: %d\n", ...
    LB.finalWindowSampleCount);

fprintf("Final-window violation: %d\n", ...
    LB.finalWindowViolation);

fprintf("Task success: %d\n",LB.taskSuccess);

fprintf("Episode return: %.6f\n",LB.episodeReturn);

fprintf("Terminal reward: %.6f\n", ...
    LB.rewardHistory(LB.stepCount));

fprintf("Failure reason: %s\n",LB.failureReason);

%% 6. Generate experiment metrics

metrics = struct();

metrics.sequenceA.success = LA.taskSuccess;
metrics.sequenceA.finalWindowViolation = ...
    LA.finalWindowViolation;
metrics.sequenceA.finalMaximumError = ...
    LA.finalWindowMaxError;
metrics.sequenceA.finalMeanError = ...
    LA.finalWindowMeanError;
metrics.sequenceA.episodeReturn = LA.episodeReturn;
metrics.sequenceA.terminalReward = LA.rewardHistory(end);
metrics.sequenceA.terminationStep = find(LA.doneHistory,1);

metrics.sequenceB.success = sequenceBSuccess;
metrics.sequenceB.finalWindowViolation = ...
    LB.finalWindowViolation;
metrics.sequenceB.finalMaximumError = ...
    LB.finalWindowMaxError;
metrics.sequenceB.finalMeanError = ...
    LB.finalWindowMeanError;
metrics.sequenceB.episodeReturn = LB.episodeReturn;
metrics.sequenceB.terminalReward = ...
    LB.rewardHistory(LB.stepCount);
metrics.sequenceB.terminationStep = ...
    find(LB.doneHistory,1);

metrics.controller.Kp = Kp;
metrics.controller.damping = lambda;
metrics.controller.saturationCount = ...
    controllerSaturationCount;

%% 7. Save numerical evidence

save(fullfile(resultsDir, ...
    "P02C6_HandConstructedSequences.mat"), ...
    "cfg","metrics","LA","LB", ...
    "actionSequenceA","actionSequenceB", ...
    "Kp","lambda","-v7.3");

%% 8. Plot Sequence A

figA = plotSequenceResults( ...
    LA,cfg, ...
    "Sequence A - Zero Action", ...
    fullfile(resultsDir,"P02C6_SequenceA"));

%% 9. Plot Sequence B

figB = plotSequenceResults( ...
    LB,cfg, ...
    "Sequence B - Jacobian Tracking", ...
    fullfile(resultsDir,"P02C6_SequenceB"));

%% 10. Compare TCP trajectories

figC = figure("Color","w", ...
    "Position",[100 100 1100 750]);

hold on;
grid on;
box on;

plot3(LA.targetHistory(:,1), ...
      LA.targetHistory(:,2), ...
      LA.targetHistory(:,3), ...
      "k--","LineWidth",2);

plot3(LA.tcpHistory(:,1), ...
      LA.tcpHistory(:,2), ...
      LA.tcpHistory(:,3), ...
      "r-","LineWidth",1.8);

plot3(LB.tcpHistory(:,1), ...
      LB.tcpHistory(:,2), ...
      LB.tcpHistory(:,3), ...
      "b-","LineWidth",1.8);

xlabel("X (m)");
ylabel("Y (m)");
zlabel("Z (m)");

title("TCP Tracking - Hand-Constructed Experiments");

legend("Moving target", ...
       "Sequence A - Zero action", ...
       "Sequence B - Jacobian tracking", ...
       "Location","best");

axis equal;
view(40,25);

savefig(figC,fullfile(resultsDir, ...
    "P02C6_TCP_Trajectory_Comparison.fig"));

exportgraphics(figC,fullfile(resultsDir, ...
    "P02C6_TCP_Trajectory_Comparison.png"), ...
    "Resolution",200);

%% 11. Final report

fprintf("\n====================================\n");
fprintf("STEP 02C.6 - EXPERIMENT SUMMARY\n");
fprintf("====================================\n");

fprintf("Sequence A - Expected failure: %d\n", ...
    metrics.sequenceA.finalWindowViolation && ...
    ~metrics.sequenceA.success);

fprintf("Sequence B - Expected success: %d\n", ...
    metrics.sequenceB.success);

if metrics.sequenceA.finalWindowViolation && ...
        ~metrics.sequenceA.success && ...
        metrics.sequenceB.success

    fprintf("\nSTEP 02C.6 PASSED.\n");

else

    fprintf("\nSTEP 02C.6 NEEDS FURTHER INVESTIGATION.\n");

    fprintf("Numerical results and plots have been saved.\n");

end

fprintf("\nResults directory:\n%s\n",resultsDir);


%% LOCAL FUNCTION - Plot one experiment

function fig = plotSequenceResults(L,cfg, ...
    figureTitle,fileBase)

    N = cfg.maxSteps;

    tState = (0:N)'*cfg.dt;
    tAction = (1:N)'*cfg.dt;

    finalWindowStart = ...
        cfg.duration-cfg.finalAssessmentTime;

    fig = figure("Color","w", ...
        "Position",[100 100 1250 800]);

    tiledlayout(fig,2,2, ...
        "TileSpacing","compact", ...
        "Padding","compact");

    %% Reward

    nexttile;

    plot(tAction,L.rewardHistory, ...
        "LineWidth",1.5);

    grid on;
    xlabel("Time (s)");
    ylabel("Reward");

    title("Reward per transition");

    %% Tracking error

    nexttile;

    plot(tState,1000*L.trackingDistanceHistory, ...
        "LineWidth",1.5);

    hold on;

    yline(1000*cfg.posTol,"r--", ...
        "20 mm tolerance","LineWidth",1.4);

    xline(finalWindowStart,"k--", ...
        "Final assessment");

    grid on;

    xlabel("Time (s)");
    ylabel("Tracking error (mm)");

    title("TCP tracking error");

    %% Final-window violation flag

    nexttile;

    stairs(tState, ...
        double(L.finalWindowViolationHistory), ...
        "LineWidth",1.7);

    hold on;

    xline(finalWindowStart,"k--");

    ylim([-0.05 1.05]);

    yticks([0 1]);

    grid on;

    xlabel("Time (s)");
    ylabel("Violation flag");

    title("Final-window violation history");

    %% Episode termination flag

    nexttile;

    stairs(tAction,double(L.doneHistory), ...
        "LineWidth",1.7);

    ylim([-0.05 1.05]);

    yticks([0 1]);

    grid on;

    xlabel("Time (s)");
    ylabel("Termination flag");

    title("Episode termination");

    sgtitle(fig,figureTitle, ...
        "FontWeight","bold");
    
    fileBase = string(fileBase);

    savefig(fig,fileBase + ".fig");

    exportgraphics(fig,fileBase + ".png", ...
    "Resolution",200);

end
