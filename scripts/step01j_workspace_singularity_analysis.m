
%% STEP 01J - WORKSPACE SINGULARITY AND MANIPULABILITY ANALYSIS
% Project: Franka Moving-Target Tracking RL
% MATLAB: R2025b

clear; clc; close all;

%% 1. Project setup

projectRoot = fileparts(fileparts(mfilename("fullpath")));

addpath(genpath(fullfile(projectRoot, "src")));

figDir = fullfile(projectRoot, ...
    "results", "progress1", "figures");

dataDir = fullfile(projectRoot, ...
    "results", "progress1", "data");

if ~isfolder(figDir), mkdir(figDir); end
if ~isfolder(dataDir), mkdir(dataDir); end

rng(20261116, "twister");

%% 2. Analysis parameters

nSamples = 5000;
nCollisionChecks = 1000;

nearSingularKappa = 100;

% Reference Cartesian speed for velocity-demand analysis
testCartesianSpeed = 0.005;

%% 3. Load Panda model

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

%% 4. Load validated reference configuration

referenceFile = fullfile(dataDir, ...
    "P01_Validated_Reference.mat");

if isfile(referenceFile)

    referenceData = load(referenceFile);

    assert(isfield(referenceData, "qRef"), ...
        "Reference file does not contain qRef.");

    qRefFull = referenceData.qRef(:);

    if isfield(referenceData, "validReference")
        assert(referenceData.validReference, ...
            "Reference configuration is not validated.");
    end

else

    qRefFull = [ ...
        0; 0; 0; -1.5708; 0; 1.8675; 0; 0.02; 0.02];

end

assert(numel(qRefFull) == 9, ...
    "Reference configuration must contain nine elements.");

qRefArm = qRefFull(1:7);
qGripper = qRefFull(8:9);

%% 5. Define validated TCP transformation

% Default transformation recovered from Step 01I.
% Load the stored full-precision transformation when available.

T_F_TCP = [
    cos(pi/4),  sin(pi/4),  0,  0;
   -sin(pi/4),  cos(pi/4),  0,  0;
    0,          0,          1,  0.1034;
    0,          0,          0,  1
];

tcpFile = fullfile(dataDir, ...
    "P01i_Position_Jacobian_Analysis.mat");

tcpSource = "Step 01I reference value";

if isfile(tcpFile)

    tcpData = load(tcpFile);

    if isfield(tcpData, "T_F_TCP")
        T_F_TCP = tcpData.T_F_TCP;
        tcpSource = "Step 01I MAT file";
    end

end

assert(isequal(size(T_F_TCP), [4 4]), ...
    "TCP transformation must be 4x4.");

assert(norm(T_F_TCP(4,:) - [0 0 0 1]) < 1e-10, ...
    "Invalid homogeneous transformation.");

assert(norm(T_F_TCP(1:3,1:3)' * ...
    T_F_TCP(1:3,1:3) - eye(3), "fro") < 1e-8, ...
    "TCP rotation matrix is not orthonormal.");

disp("=== TCP TRANSFORMATION ===");
disp(T_F_TCP);
fprintf("TCP source: %s\n", tcpSource);

%% 6. Extract joint limits

bodyNames = [
    "panda_link1"
    "panda_link2"
    "panda_link3"
    "panda_link4"
    "panda_link5"
    "panda_link6"
    "panda_link7"
    "panda_leftfinger"
    "panda_rightfinger"
];

lowerFull = zeros(9,1);
upperFull = zeros(9,1);

for k = 1:9

    body = getBody(robot, bodyNames(k));

    limits = body.Joint.PositionLimits;

    lowerFull(k) = limits(1);
    upperFull(k) = limits(2);

end

lowerArm = lowerFull(1:7);
upperArm = upperFull(1:7);

assert(all(qRefFull >= lowerFull - 1e-9 & ...
           qRefFull <= upperFull + 1e-9), ...
           "Reference configuration violates joint limits.");

jointUnits = [
    repmat("rad",7,1)
    repmat("m",2,1)
];

jointLimitsTable = table( ...
    bodyNames, lowerFull, upperFull, jointUnits, ...
    VariableNames=["Body","LowerLimit","UpperLimit","Units"]);

disp("=== JOINT LIMITS ===");
disp(jointLimitsTable);

writetable(jointLimitsTable, ...
    fullfile(dataDir, "P01J_Joint_Limits.csv"));

%% 7. Create robot model with attached TCP frame

% The original robot remains unchanged.

robotTCP = copy(robot);

flangeBody = getBody(robotTCP, "panda_link8");

addFrame(flangeBody, ...
    "panda_tcp", ...
    "panda_link8", ...
    T_F_TCP);

%% 8. Validate the workspace Jacobian calculation

referenceResult = getTCPJacobian( ...
    robot, qRefArm, T_F_TCP, qGripper);

JReference = geometricJacobian( ...
    robotTCP, qRefFull, "panda_tcp");

referenceJacobianDifference = norm( ...
    JReference(:,1:7) - referenceResult.JDirect, "fro");

fprintf("\nReference Jacobian difference: %.3e\n", ...
    referenceJacobianDifference);

assert(referenceJacobianDifference < 1e-8, ...
    "Workspace Jacobian does not match validated TCP Jacobian.");

disp("PASS: Workspace Jacobian calculation validated.");

%% 9. Generate random joint configurations

qSamples = lowerArm + ...
    (upperArm - lowerArm).*rand(7,nSamples);

% Include our validated reference as the first sample.

qSamples(:,1) = qRefArm;

fprintf("\nNumber of configurations: %d\n", nSamples);

%% 10. Initialize analysis arrays

tcpPositions = zeros(nSamples,3);

singularValues = zeros(nSamples,3);

conditionNumber = zeros(nSamples,1);

manipulability = zeros(nSamples,1);

jacobianRank = zeros(nSamples,1);

rankTolerance = zeros(nSamples,1);

requiredWeakDirectionJointSpeed = zeros(nSamples,1);

isNumericallySingular = false(nSamples,1);

%% 11. Workspace kinematic analysis

disp("=== WORKSPACE KINEMATIC ANALYSIS ===");

for i = 1:nSamples

    qArm = qSamples(:,i);

    qFull = [qArm; qGripper];

    %% TCP position

    T_B_TCP = forwardKinematicsTCP( ...
        robot, qArm, T_F_TCP, qGripper);

    tcpPositions(i,:) = T_B_TCP(1:3,4)';

    %% TCP geometric Jacobian

    JFull = geometricJacobian( ...
        robotTCP, qFull, "panda_tcp");

    assert(size(JFull,1) == 6 && ...
           size(JFull,2) >= 7, ...
           "Unexpected TCP Jacobian dimensions.");

    % Angular velocity rows: 1:3
    % Linear velocity rows: 4:6

    JPosition = JFull(4:6,1:7);

    %% Singular Value Decomposition

    sigma = svd(JPosition, "econ");

    singularValues(i,:) = sigma(:)';

    sigmaMax = sigma(1);
    sigmaMin = sigma(3);

    %% Numerical rank

    rankTolerance(i) = ...
        max(size(JPosition))*eps(sigmaMax);

    jacobianRank(i) = ...
        sum(sigma > rankTolerance(i));

    isNumericallySingular(i) = ...
        jacobianRank(i) < 3;

    %% Condition number

    if sigmaMin > rankTolerance(i)

        conditionNumber(i) = sigmaMax/sigmaMin;

    else

        conditionNumber(i) = Inf;

    end

    %% Yoshikawa manipulability

    manipulability(i) = prod(sigma);

    %% Joint velocity demand in weakest direction

    if sigmaMin > rankTolerance(i)

        requiredWeakDirectionJointSpeed(i) = ...
            testCartesianSpeed/sigmaMin;

    else

        requiredWeakDirectionJointSpeed(i) = Inf;

    end

    if mod(i,500) == 0
        fprintf("Processed %d / %d configurations.\n", ...
            i, nSamples);
    end

end

%% 12. Preliminary near-singularity classification

% This threshold is for initial screening only.
% It will be reviewed using the resulting distributions.

nearSingular = ...
    isNumericallySingular | ...
    conditionNumber >= nearSingularKappa;

sigmaMin = singularValues(:,3);

%% 13. Self-collision analysis

disp("=== SELF-COLLISION ANALYSIS ===");

skipPairs = pandaCollisionSkipPairs(robot);

collisionChecked = false(nSamples,1);

selfCollision = false(nSamples,1);

collisionPairCount = zeros(nSamples,1);

collisionSamplePairs = cell(nSamples,1);

pairSampleIndex = zeros(0,1);

pairBodyA = strings(0,1);

pairBodyB = strings(0,1);

% Always include the reference configuration.

nCollisionChecks = min(nCollisionChecks,nSamples);

collisionIndices = unique([ ...
    1; randperm(nSamples,nCollisionChecks-1)']);

collisionIndices = sort(collisionIndices);

for k = 1:numel(collisionIndices)

    i = collisionIndices(k);

    qFull = [qSamples(:,i); qGripper];

    [pairs, collisionFlag] = ...
        listSelfCollisionPairs(robot,qFull,skipPairs);

    collisionChecked(i) = true;

    selfCollision(i) = any(collisionFlag,"all");

    collisionPairCount(i) = height(pairs);

    collisionSamplePairs{i} = pairs;

    if ~isempty(pairs)

        nPairs = height(pairs);

        pairSampleIndex = [
            pairSampleIndex
            repmat(i,nPairs,1)
        ];

        pairBodyA = [
            pairBodyA
            string(pairs.BodyA)
        ];

        pairBodyB = [
            pairBodyB
            string(pairs.BodyB)
        ];

    end

    if mod(k,100) == 0
        fprintf("Collision checks: %d / %d\n", ...
            k,numel(collisionIndices));
    end

end

collisionResults = table( ...
    collisionIndices(:), ...
    selfCollision(collisionIndices), ...
    collisionPairCount(collisionIndices), ...
    VariableNames=[ ...
    "SampleIndex","SelfCollision","CollisionPairCount"]);

collisionPairTable = table( ...
    pairSampleIndex, pairBodyA, pairBodyB, ...
    VariableNames=["SampleIndex","BodyA","BodyB"]);

%% 14. Build workspace results table

sampleIndex = (1:nSamples)';

metricsTable = table( ...
    sampleIndex, ...
    qSamples(1,:)', ...
    qSamples(2,:)', ...
    qSamples(3,:)', ...
    qSamples(4,:)', ...
    qSamples(5,:)', ...
    qSamples(6,:)', ...
    qSamples(7,:)', ...
    tcpPositions(:,1), ...
    tcpPositions(:,2), ...
    tcpPositions(:,3), ...
    singularValues(:,1), ...
    singularValues(:,2), ...
    singularValues(:,3), ...
    conditionNumber, ...
    manipulability, ...
    requiredWeakDirectionJointSpeed, ...
    jacobianRank, ...
    isNumericallySingular, ...
    nearSingular, ...
    collisionChecked, ...
    selfCollision, ...
    collisionPairCount, ...
    VariableNames=[ ...
    "SampleIndex", ...
    "J1_rad","J2_rad","J3_rad","J4_rad", ...
    "J5_rad","J6_rad","J7_rad", ...
    "TCP_X_m","TCP_Y_m","TCP_Z_m", ...
    "SigmaMax","SigmaMiddle","SigmaMin", ...
    "ConditionNumber","Manipulability", ...
    "WeakDirectionJointSpeed_rad_s", ...
    "JacobianRank","NumericallySingular", ...
    "NearSingular_Kappa100", ...
    "CollisionChecked","SelfCollision", ...
    "CollisionPairCount"]);

%% 15. Save numerical results

writetable(metricsTable, ...
    fullfile(dataDir, ...
    "P01J_Workspace_Singularity_Samples.csv"));

writetable(collisionResults, ...
    fullfile(dataDir, ...
    "P01J_Collision_Sample_Results.csv"));

writetable(collisionPairTable, ...
    fullfile(dataDir, ...
    "P01J_Collision_Pairs.csv"));

%% 16. Figure 1 - Workspace minimum singular value

fig1 = figure( ...
    Color="white", ...
    Position=[100 100 1100 800]);

ax1 = axes(Parent=fig1);

scatter3(ax1, ...
    tcpPositions(:,1), ...
    tcpPositions(:,2), ...
    tcpPositions(:,3), ...
    20, sigmaMin, "filled");

hold(ax1,"on");

% Highlight detected self-collision samples.

collidingIndices = collisionIndices( ...
    selfCollision(collisionIndices));

if ~isempty(collidingIndices)

    scatter3(ax1, ...
        tcpPositions(collidingIndices,1), ...
        tcpPositions(collidingIndices,2), ...
        tcpPositions(collidingIndices,3), ...
        55,"r","x","LineWidth",1.5);

end

hold(ax1,"off");

colormap(fig1,turbo);

cb = colorbar(ax1);
cb.Label.String = "Minimum singular value (m/rad)";

xlabel(ax1,"X (m)");
ylabel(ax1,"Y (m)");
zlabel(ax1,"Z (m)");

title(ax1,"Panda Workspace - Minimum Singular Value");

axis(ax1,"equal");
grid(ax1,"on");
view(ax1,135,25);

exportgraphics(fig1, ...
    fullfile(figDir, ...
    "P01J_Workspace_Min_Singular_Value.png"), ...
    Resolution=300);

savefig(fig1, ...
    fullfile(figDir, ...
    "P01J_Workspace_Min_Singular_Value.fig"));

%% 17. Figure 2 - Manipulability distribution in workspace

fig2 = figure( ...
    Color="white", ...
    Position=[120 120 1100 800]);

ax2 = axes(Parent=fig2);

logManipulability = log10( ...
    max(manipulability,realmin));

scatter3(ax2, ...
    tcpPositions(:,1), ...
    tcpPositions(:,2), ...
    tcpPositions(:,3), ...
    20,logManipulability,"filled");

colormap(fig2,turbo);

cb = colorbar(ax2);
cb.Label.String = "log10(Manipulability)";

xlabel(ax2,"X (m)");
ylabel(ax2,"Y (m)");
zlabel(ax2,"Z (m)");

title(ax2,"Panda Workspace - Manipulability");

axis(ax2,"equal");
grid(ax2,"on");
view(ax2,135,25);

exportgraphics(fig2, ...
    fullfile(figDir, ...
    "P01J_Workspace_Manipulability.png"), ...
    Resolution=300);

savefig(fig2, ...
    fullfile(figDir, ...
    "P01J_Workspace_Manipulability.fig"));

%% 18. Figure 3 - Minimum singular value distribution

fig3 = figure( ...
    Color="white", ...
    Position=[140 140 1000 650]);

histogram(sigmaMin,50);

xlabel("Minimum Singular Value (m/rad)");
ylabel("Number of Configurations");

title("Distribution of Minimum Singular Values");

grid on;

exportgraphics(fig3, ...
    fullfile(figDir, ...
    "P01J_Singular_Value_Distribution.png"), ...
    Resolution=300);

savefig(fig3, ...
    fullfile(figDir, ...
    "P01J_Singular_Value_Distribution.fig"));

%% 19. Figure 4 - Condition number distribution

fig4 = figure( ...
    Color="white", ...
    Position=[160 160 1000 650]);

finiteKappa = conditionNumber( ...
    isfinite(conditionNumber));

histogram(log10(finiteKappa),50);

hold on;

xline(log10(nearSingularKappa), ...
    "--r","Preliminary threshold");

hold off;

xlabel("log10(Condition Number)");
ylabel("Number of Configurations");

title("Jacobian Condition Number Distribution");

grid on;

exportgraphics(fig4, ...
    fullfile(figDir, ...
    "P01J_Condition_Number_Distribution.png"), ...
    Resolution=300);

savefig(fig4, ...
    fullfile(figDir, ...
    "P01J_Condition_Number_Distribution.fig"));

%% 20. Save complete analysis data

analysisFile = fullfile(dataDir, ...
    "P01J_Workspace_Singularity_Analysis.mat");

save(analysisFile, ...
    "qSamples", ...
    "qRefFull", ...
    "qGripper", ...
    "T_F_TCP", ...
    "tcpSource", ...
    "tcpPositions", ...
    "singularValues", ...
    "sigmaMin", ...
    "conditionNumber", ...
    "manipulability", ...
    "jacobianRank", ...
    "rankTolerance", ...
    "isNumericallySingular", ...
    "nearSingular", ...
    "requiredWeakDirectionJointSpeed", ...
    "metricsTable", ...
    "jointLimitsTable", ...
    "collisionResults", ...
    "collisionPairTable", ...
    "collisionSamplePairs", ...
    "skipPairs", ...
    "referenceJacobianDifference", ...
    "-v7.3");

%% 21. Validation summary

fprintf("\n========================================\n");
fprintf("       STEP 01J - SUMMARY\n");
fprintf("========================================\n");

fprintf("Total configurations: %d\n",nSamples);

fprintf("Jacobian reference difference: %.3e\n", ...
    referenceJacobianDifference);

fprintf("Minimum sigma (minimum): %.6f\n", ...
    min(sigmaMin));

fprintf("Minimum sigma (median): %.6f\n", ...
    median(sigmaMin));

fprintf("Minimum sigma (maximum): %.6f\n", ...
    max(sigmaMin));

fprintf("Numerically singular configurations: %d\n", ...
    sum(isNumericallySingular));

fprintf("Preliminary near-singular configurations: %d\n", ...
    sum(nearSingular));

fprintf("Near-singularity threshold: kappa >= %.1f\n", ...
    nearSingularKappa);

fprintf("Minimum manipulability: %.6e\n", ...
    min(manipulability));

fprintf("Median manipulability: %.6e\n", ...
    median(manipulability));

fprintf("Maximum manipulability: %.6e\n", ...
    max(manipulability));

fprintf("\nCollision checks performed: %d\n", ...
    numel(collisionIndices));

fprintf("Self-colliding configurations: %d\n", ...
    sum(selfCollision(collisionIndices)));

fprintf("Reference Jacobian validation: PASS\n");

fprintf("\nStep 01J completed.\n");
fprintf("Figures and data saved successfully.\n");
