
%% STEP 01I - POSITION JACOBIAN AND NULL-SPACE ANALYSIS
% Project: Moving-Target Tracking using RL
% Purpose: Investigate Panda position redundancy and singularities.
% MATLAB: R2025b

clear; clc; close all;

%% 1. Project directories

projectRoot = fileparts(fileparts(mfilename("fullpath")));

addpath(genpath(fullfile(projectRoot, "src")));

figureDir = fullfile(projectRoot, ...
    "results", "progress1", "figures");

dataDir = fullfile(projectRoot, ...
    "results", "progress1", "data");

if ~isfolder(figureDir)
    mkdir(figureDir);
end

if ~isfolder(dataDir)
    mkdir(dataDir);
end

%% 2. Load validated robot configuration and TCP

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

refFile = fullfile(dataDir, ...
    "P01_Validated_Reference.mat");

tcpFile = fullfile(dataDir, ...
    "P01_EndEffector_Inspection.mat");

assert(isfile(refFile), "Validated reference file missing.");
assert(isfile(tcpFile), "TCP inspection file missing.");

refData = load(refFile, "qRef");
tcpData = load(tcpFile, "T_F_TCP");

qRefStored = refData.qRef(:);
T_F_TCP = tcpData.T_F_TCP;

% Separate arm joints from gripper joints.

if numel(qRefStored) == 9

    qRef = qRefStored(1:7);
    qGripper = qRefStored(8:9);

    fprintf("Loaded 9-DOF reference configuration.\n");
    fprintf("Separated 7 arm joints and 2 finger joints.\n");

elseif numel(qRefStored) == 7

    qRef = qRefStored;
    qGripper = [0.02; 0.02];

    fprintf("Loaded 7-DOF arm reference configuration.\n");

else

    error("Unexpected reference configuration size: %d", ...
        numel(qRefStored));

end

fprintf("Arm configuration dimensions: %d\n", numel(qRef));
fprintf("Gripper configuration dimensions: %d\n", numel(qGripper));

%% 3. Calculate the TCP Jacobian

jacInfo = getTCPJacobian( ...
    robot, qRef, T_F_TCP, qGripper);

% Both Jacobians use angular-first, linear-second convention.
J6 = jacInfo.JShifted;
J6Direct = jacInfo.JDirect;

assert(isequal(size(J6), [6 7]), ...
    "Unexpected TCP Jacobian dimensions.");

% Extract translational rows only.
Jp = J6(4:6, :);
JpDirect = J6Direct(4:6, :);

fprintf("\n=== POSITION JACOBIAN ===\n");
disp(Jp);

fprintf("Dimensions: %d x %d\n", size(Jp));

% Compare the two TCP Jacobian calculations.
jacobianDifference = norm(Jp - JpDirect, "fro");

relativeDifference = jacobianDifference / ...
    max(norm(JpDirect, "fro"), eps);

fprintf("Relative Jacobian difference: %.3e\n", ...
    relativeDifference);

%% 4. Singular Value Decomposition

[U, S, V] = svd(Jp);

singularValues = diag(S);

rankTolerance = max(size(Jp)) * eps(norm(Jp));

rankJp = sum(singularValues > rankTolerance);

nullity = 7 - rankJp;

fprintf("\n=== SVD AND RANK ANALYSIS ===\n");

disp("Singular values:");
disp(singularValues);

fprintf("Rank: %d\n", rankJp);
fprintf("Null-space dimension: %d\n", nullity);

if singularValues(end) > rankTolerance
    conditionNumber = singularValues(1) / singularValues(end);
else
    conditionNumber = Inf;
end

fprintf("Condition number: %.6f\n", conditionNumber);

%% 5. Extract null-space basis

% Full SVD is used so that the complete right null-space is available.

Vnull = V(:, rankJp+1:end);

fprintf("\nNull-space basis dimensions: %d x %d\n", ...
    size(Vnull));

nullBasisError = norm(Jp * Vnull, "fro");

fprintf("Null-space basis error: %.3e\n", nullBasisError);

%% 6. Moore-Penrose pseudoinverse

JpPlus = pinv(Jp, rankTolerance);

fprintf("\n=== PSEUDOINVERSE ===\n");

disp(JpPlus);

fprintf("Pseudoinverse dimensions: %d x %d\n", ...
    size(JpPlus));

% Compare with the analytical full-row-rank expression.

if rankJp == 3

    JpPlusFormula = Jp' / (Jp * Jp');

    formulaDifference = norm( ...
        JpPlus - JpPlusFormula, "fro");

    fprintf("Formula comparison error: %.3e\n", ...
        formulaDifference);

else

    fprintf("Full-row-rank formula cannot be used here.\n");

end

%% 7. Null-space projector

N = eye(7) - JpPlus * Jp;

fprintf("\n=== NULL-SPACE PROJECTOR ===\n");

disp(N);

projectorError = norm(N*N - N, "fro");
symmetryError = norm(N - N', "fro");
nullProjectionError = norm(Jp*N, "fro");

fprintf("Idempotence error: %.3e\n", projectorError);
fprintf("Symmetry error: %.3e\n", symmetryError);
fprintf("Jp*N error: %.3e\n", nullProjectionError);

%% 8. Test primary and secondary motion

% Illustrative Cartesian velocity (m/s).
% This is a mathematical test, not the final target trajectory.

vDesired = [0.005; 0; 0];

% Minimum-norm primary solution.
qdotPrimary = JpPlus * vDesired;

% Arbitrary secondary joint-velocity direction (rad/s).
zTest = 0.1 * [1; -1; 1; -1; 1; -1; 1];

% Project the secondary motion into the null space.
qdotNull = N * zTest;

% Combine primary and secondary motions.
qdotCombined = qdotPrimary + qdotNull;

primaryResidual = norm(Jp*qdotPrimary - vDesired);

nullResidual = norm(Jp*qdotNull);

combinedResidual = norm(Jp*qdotCombined - vDesired);

fprintf("\n=== PRIMARY / SECONDARY MOTION ===\n");

fprintf("Desired TCP velocity:\n");
disp(vDesired);

fprintf("Primary tracking residual: %.3e m/s\n", ...
    primaryResidual);

fprintf("Null-space TCP velocity: %.3e m/s\n", ...
    nullResidual);

fprintf("Combined tracking residual: %.3e m/s\n", ...
    combinedResidual);

%% 9. Damped Least Squares comparison

% Initial diagnostic damping parameter.
% We will investigate its sensitivity separately.

lambdaDLS = 0.01;

JDLS = Jp' / ...
    (Jp*Jp' + lambdaDLS^2 * eye(3));

qdotDLS = JDLS * vDesired;

dlsResidual = norm(Jp*qdotDLS - vDesired);

fprintf("\n=== DAMPED LEAST SQUARES ===\n");

fprintf("Lambda: %.4f m/rad\n", lambdaDLS);

fprintf("DLS joint velocity norm: %.6f rad/s\n", ...
    norm(qdotDLS));

fprintf("DLS tracking residual: %.3e m/s\n", ...
    dlsResidual);

%% 10. Visualize singular values

fig1 = figure( ...
    Name="Panda Position Jacobian - Singular Values", ...
    Color="white");

bar(singularValues);

xlabel("Singular Value Index");
ylabel("Singular Value (m/rad)");

title("TCP Position Jacobian - SVD");

xticks(1:numel(singularValues));
grid on;

exportgraphics(fig1, ...
    fullfile(figureDir, "P01i_Position_Singular_Values.png"), ...
    Resolution=300);

savefig(fig1, ...
    fullfile(figureDir, "P01i_Position_Singular_Values.fig"));

%% 11. Compare joint velocity contributions

fig2 = figure( ...
    Name="Panda Primary and Null-Space Motion", ...
    Color="white");

velocityData = [ ...
    qdotPrimary, ...
    qdotNull, ...
    qdotCombined, ...
    qdotDLS];

bar(velocityData);

xlabel("Arm Joint");
ylabel("Joint Velocity (rad/s)");

title("Primary, Secondary and DLS Joint Velocities");

xticks(1:7);
xticklabels(compose("J%d", 1:7));

legend( ...
    "Primary", ...
    "Null-space", ...
    "Combined", ...
    "DLS", ...
    Location="best");

grid on;

exportgraphics(fig2, ...
    fullfile(figureDir, "P01i_Joint_Velocity_Comparison.png"), ...
    Resolution=300);

savefig(fig2, ...
    fullfile(figureDir, "P01i_Joint_Velocity_Comparison.fig"));

%% 12. Save numerical results

singularTable = table( ...
    (1:numel(singularValues))', ...
    singularValues, ...
    VariableNames=["Index", "SingularValue"]);

velocityTable = table( ...
    (1:7)', ...
    qdotPrimary, ...
    qdotNull, ...
    qdotCombined, ...
    qdotDLS, ...
    VariableNames=[ ...
        "Joint", ...
        "Primary_rad_s", ...
        "NullSpace_rad_s", ...
        "Combined_rad_s", ...
        "DLS_rad_s"]);

writetable(singularTable, ...
    fullfile(dataDir, "P01i_Singular_Values.csv"));

writetable(velocityTable, ...
    fullfile(dataDir, "P01i_Joint_Velocities.csv"));

writematrix(Jp, ...
    fullfile(dataDir, "P01i_Position_Jacobian.csv"));

writematrix(JpPlus, ...
    fullfile(dataDir, "P01i_Pseudoinverse.csv"));

writematrix(N, ...
    fullfile(dataDir, "P01i_Nullspace_Projector.csv"));

save(fullfile(dataDir, ...
    "P01i_Position_Jacobian_Analysis.mat"));

%% 13. Final validation summary

fprintf("\n====================================\n");
fprintf("POSITION JACOBIAN VALIDATION SUMMARY\n");
fprintf("====================================\n");

fprintf("Jacobian dimensions: %d x %d\n", size(Jp));

fprintf("Rank: %d\n", rankJp);

fprintf("Null-space dimension: %d\n", nullity);

fprintf("Condition number: %.6f\n", conditionNumber);

fprintf("Null-space error: %.3e\n", nullResidual);

fprintf("Combined tracking error: %.3e m/s\n", ...
    combinedResidual);

if rankJp == 3 && ...
        nullProjectionError < 1e-8 && ...
        combinedResidual < 1e-8

    fprintf("\nPASS: Position redundancy verified.\n");

else

    fprintf("\nREVIEW: Check rank and numerical residuals.\n");

end

fprintf("\nStep 01I completed.\n");
