
%% STEP 01L - WORKSPACE SAMPLING AND COVERAGE CONVERGENCE
% Project: Franka Moving-Target Tracking RL
% MATLAB: R2025b
%
% Purpose:
% Compare uniform random and space-filling joint-space sampling.
% Investigate convergence of workspace boundaries, voxel occupancy,
% and TCP dexterity statistics.
%
% No collision checking is performed in this step.

clear; clc; close all;

%% 1. Project setup

root = fileparts(fileparts(mfilename("fullpath")));

addpath(genpath(fullfile(root,"src")));

dataDir = fullfile(root,"results","progress1","data");
figDir = fullfile(root,"results","progress1","figures");

if ~isfolder(dataDir), mkdir(dataDir); end
if ~isfolder(figDir), mkdir(figDir); end

%% 2. Experiment parameters

sampleSizes = [2048 4096 8192 16384];

maxSamples = max(sampleSizes);

voxelSizes = [0.025 0.05 0.10];

randomSeed = 20261116;
spaceFillingSeed = 20261117;

% Preliminary convergence criteria

boundaryTolerance = 0.5;     % Percent
newVoxelTolerance = 1.0;     % Percent per doubling
dexterityTolerance = 2.0;    % Percent

requiredPasses = 2;

%% 3. Load validated reference configuration

referenceFile = fullfile(dataDir, ...
    "P01_Validated_Reference.mat");

tcpFile = fullfile(dataDir, ...
    "P01i_Position_Jacobian_Analysis.mat");

assert(isfile(referenceFile), ...
    "Validated reference MAT file is missing.");

assert(isfile(tcpFile), ...
    "Step 01I TCP MAT file is missing.");

refData = load(referenceFile);
tcpData = load(tcpFile);

assert(isfield(refData,"qRef"), ...
    "Reference file does not contain qRef.");

assert(isfield(tcpData,"T_F_TCP"), ...
    "Step 01I file does not contain T_F_TCP.");

qRefFull = refData.qRef(:);

T_F_TCP = tcpData.T_F_TCP;

assert(numel(qRefFull)==9, ...
    "Reference configuration must contain nine joints.");

qRefArm = qRefFull(1:7);
qGripper = qRefFull(8:9);

if isfield(refData,"validReference")
    assert(refData.validReference, ...
        "Reference configuration has not been validated.");
end

%% 4. Load robot and extract joint limits

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

bodyNames = [
    "panda_link1"
    "panda_link2"
    "panda_link3"
    "panda_link4"
    "panda_link5"
    "panda_link6"
    "panda_link7"
];

lowerArm = zeros(7,1);
upperArm = zeros(7,1);

for k = 1:7

    body = getBody(robot,bodyNames(k));

    limits = body.Joint.PositionLimits;

    lowerArm(k) = limits(1);
    upperArm(k) = limits(2);

end

assert(all(qRefArm >= lowerArm-1e-9 & ...
           qRefArm <= upperArm+1e-9), ...
    "Reference arm configuration violates joint limits.");

assert(all(qGripper >= 0 & qGripper <= 0.04), ...
    "Reference gripper configuration violates joint limits.");

fprintf("=== JOINT SPACE ===\n");

fprintf("Arm DOF: 7\n");
fprintf("Gripper DOF: 2\n");

disp("Reference arm configuration:");
disp(qRefArm');

disp("Fixed gripper configuration:");
disp(qGripper');

%% 5. Attach the validated TCP frame

robotTCP = copy(robot);

flangeBody = getBody(robotTCP,"panda_link8");

addFrame(flangeBody, ...
    "panda_tcp", ...
    "panda_link8", ...
    T_F_TCP);

%% 6. Validate TCP FK and Jacobian conventions

TReference = getTransform( ...
    robotTCP,qRefFull,"panda_tcp");

if exist("forwardKinematicsTCP","file")==2

    TReferenceHelper = forwardKinematicsTCP( ...
        robot,qRefArm,T_F_TCP,qGripper);

    fkDifference = norm( ...
        TReference-TReferenceHelper,"fro");

    fprintf("\nReference FK difference: %.3e\n", ...
        fkDifference);

    assert(fkDifference < 1e-8, ...
        "TCP forward kinematics validation failed.");

end

assert(exist("getTCPJacobian","file")==2, ...
    "Existing getTCPJacobian helper is missing.");

jacInfo = getTCPJacobian( ...
    robot,qRefArm,T_F_TCP,qGripper);

JReference = geometricJacobian( ...
    robotTCP,qRefFull,"panda_tcp");

jacobianDifference = norm( ...
    JReference(:,1:7)-jacInfo.JDirect,"fro");

fprintf("Reference Jacobian difference: %.3e\n", ...
    jacobianDifference);

assert(jacobianDifference < 1e-8, ...
    "TCP Jacobian validation failed.");

disp("PASS: Existing TCP conventions preserved.");

%% 7. Generate uniform random samples

rng(randomSeed,"twister");

Urandom = rand(maxSamples,7);

qRandom = lowerArm' + ...
    Urandom.*(upperArm-lowerArm)';

% Include validated reference as first sample.

qRandom(1,:) = qRefArm';

%% 8. Generate space-filling samples

rng(spaceFillingSeed,"twister");

useSobol = true;

try

    p = sobolset(7);

    p = scramble(p,"MatousekAffineOwen");

    Uspace = net(p,maxSamples);

    spaceMethodName = "Scrambled Sobol";

catch ME

    warning("Sobol generation unavailable. " + ...
        "Using deterministic Halton fallback. %s", ...
        ME.message);

    Uspace = localHalton(maxSamples,7);

    spaceMethodName = "Halton fallback";

    useSobol = false;

end

qSpace = lowerArm' + ...
    Uspace.*(upperArm-lowerArm)';

qSpace(1,:) = qRefArm';

fprintf("\n=== SAMPLING METHODS ===\n");

fprintf("Method 1: Uniform random\n");
fprintf("Method 2: %s\n",spaceMethodName);

fprintf("Samples per method: %d\n",maxSamples);

%% 9. Evaluate random configurations

fprintf("\n=== UNIFORM RANDOM EVALUATION ===\n");

[positionRandom,sigmaRandom,manipRandom] = ...
    evaluateWorkspace(robotTCP,qRandom,qGripper);

%% 10. Evaluate space-filling configurations

fprintf("\n=== SPACE-FILLING EVALUATION ===\n");

[positionSpace,sigmaSpace,manipSpace] = ...
    evaluateWorkspace(robotTCP,qSpace,qGripper);

%% 11. Validate reference TCP position

referencePosition = TReference(1:3,4)';

fprintf("\n=== REFERENCE POSITION ===\n");

disp(referencePosition);

referencePositionErrorRandom = ...
    norm(positionRandom(1,:)-referencePosition);

referencePositionErrorSpace = ...
    norm(positionSpace(1,:)-referencePosition);

assert(referencePositionErrorRandom < 1e-9 && ...
       referencePositionErrorSpace < 1e-9, ...
       "Reference sample position validation failed.");

disp("PASS: Both methods preserve the reference sample.");

%% 12. Define a common voxel grid

% Use one common origin and bounding box for both methods.
% This ensures fair occupancy comparisons.

allPositions = [positionRandom;positionSpace];

globalMin = min(allPositions,[],1);
globalMax = max(allPositions,[],1);

globalSpan = globalMax-globalMin;

assert(all(globalSpan > 0), ...
    "Invalid workspace bounding box.");

fprintf("\n=== COMMON WORKSPACE BOUNDS ===\n");

fprintf("X: %.4f to %.4f m\n",globalMin(1),globalMax(1));
fprintf("Y: %.4f to %.4f m\n",globalMin(2),globalMax(2));
fprintf("Z: %.4f to %.4f m\n",globalMin(3),globalMax(3));

%% 13. Calculate convergence metrics

summaryRandom = summarizeSampling( ...
    "Uniform random", ...
    sampleSizes, ...
    positionRandom, ...
    sigmaRandom(:,3), ...
    manipRandom, ...
    globalMin, ...
    globalMax, ...
    voxelSizes, ...
    boundaryTolerance, ...
    newVoxelTolerance, ...
    dexterityTolerance, ...
    requiredPasses);

summarySpace = summarizeSampling( ...
    spaceMethodName, ...
    sampleSizes, ...
    positionSpace, ...
    sigmaSpace(:,3), ...
    manipSpace, ...
    globalMin, ...
    globalMax, ...
    voxelSizes, ...
    boundaryTolerance, ...
    newVoxelTolerance, ...
    dexterityTolerance, ...
    requiredPasses);

summaryTable = [
    summaryRandom
    summarySpace
];

disp("=== SAMPLING CONVERGENCE TABLE ===");

disp(summaryTable);

writetable(summaryTable, ...
    fullfile(dataDir,"P01L_Sampling_Convergence.csv"));

%% 14. Figure 1 - Workspace boundary convergence

fig1 = figure( ...
    Color="white", ...
    Position=[100 100 1200 850]);

layout1 = tiledlayout(fig1,3,1, ...
    TileSpacing="compact", ...
    Padding="compact");

axisNames = ["X","Y","Z"];

for k = 1:3

    ax = nexttile(layout1);

    minRandom = summaryRandom.( ...
        "Min"+axisNames(k)+"_m");

    maxRandom = summaryRandom.( ...
        "Max"+axisNames(k)+"_m");

    minSpace = summarySpace.( ...
        "Min"+axisNames(k)+"_m");

    maxSpace = summarySpace.( ...
        "Max"+axisNames(k)+"_m");

    plot(ax,sampleSizes,minRandom,"-o", ...
        LineWidth=1.5);

    hold(ax,"on");

    plot(ax,sampleSizes,maxRandom,"-s", ...
        LineWidth=1.5);

    plot(ax,sampleSizes,minSpace,"--o", ...
        LineWidth=1.5);

    plot(ax,sampleSizes,maxSpace,"--s", ...
        LineWidth=1.5);

    hold(ax,"off");

    ax.XScale = "log";
    ax.XTick = sampleSizes;

    xlabel(ax,"Number of configurations");
    ylabel(ax,axisNames(k)+" boundary (m)");

    title(ax,"TCP "+axisNames(k)+" boundary convergence");

    grid(ax,"on");

    if k==1

        legend(ax, ...
            "Random minimum", ...
            "Random maximum", ...
            "Space-filling minimum", ...
            "Space-filling maximum", ...
            Location="best");

    end

end

title(layout1,"Workspace Boundary Convergence");

saveWorkspaceFigure(fig1,figDir, ...
    "P01L_Boundary_Convergence");

%% 15. Figure 2 - Voxel occupancy convergence

fig2 = figure( ...
    Color="white", ...
    Position=[100 100 1200 850]);

layout2 = tiledlayout(fig2,3,1, ...
    TileSpacing="compact", ...
    Padding="compact");

voxelVariableNames = [
    "OccupiedVoxels_0025m"
    "OccupiedVoxels_0050m"
    "OccupiedVoxels_0100m"
];

for k = 1:3

    ax = nexttile(layout2);

    plot(ax,sampleSizes, ...
        summaryRandom.(voxelVariableNames(k)), ...
        "-o",LineWidth=1.5);

    hold(ax,"on");

    plot(ax,sampleSizes, ...
        summarySpace.(voxelVariableNames(k)), ...
        "--s",LineWidth=1.5);

    hold(ax,"off");

    ax.XScale = "log";
    ax.XTick = sampleSizes;

    xlabel(ax,"Number of configurations");
    ylabel(ax,"Occupied voxels");

    title(ax,sprintf( ...
        "Voxel resolution: %.1f mm", ...
        voxelSizes(k)*1000));

    legend(ax,"Uniform random", ...
        spaceMethodName,Location="best");

    grid(ax,"on");

end

title(layout2,"Voxel Occupancy Convergence");

saveWorkspaceFigure(fig2,figDir, ...
    "P01L_Voxel_Occupancy_Convergence");

%% 16. Figure 3 - Dexterity distribution convergence

fig3 = figure( ...
    Color="white", ...
    Position=[100 100 1200 850]);

layout3 = tiledlayout(fig3,2,1, ...
    TileSpacing="compact", ...
    Padding="compact");

% Minimum singular value

ax = nexttile(layout3);

plot(ax,sampleSizes, ...
    summaryRandom.SigmaMin_P05_m_per_rad,"-o");

hold(ax,"on");

plot(ax,sampleSizes, ...
    summaryRandom.SigmaMin_Median_m_per_rad,"-s");

plot(ax,sampleSizes, ...
    summaryRandom.SigmaMin_P95_m_per_rad,"-^");

plot(ax,sampleSizes, ...
    summarySpace.SigmaMin_P05_m_per_rad,"--o");

plot(ax,sampleSizes, ...
    summarySpace.SigmaMin_Median_m_per_rad,"--s");

plot(ax,sampleSizes, ...
    summarySpace.SigmaMin_P95_m_per_rad,"--^");

hold(ax,"off");

ax.XScale = "log";
ax.XTick = sampleSizes;

xlabel(ax,"Number of configurations");
ylabel(ax,"Minimum singular value (m/rad)");

title(ax,"Minimum Singular Value Convergence");

legend(ax, ...
    "Random P05","Random median","Random P95", ...
    "Space P05","Space median","Space P95", ...
    Location="best");

grid(ax,"on");

% Manipulability

ax = nexttile(layout3);

plot(ax,sampleSizes, ...
    summaryRandom.Manip_P05,"-o");

hold(ax,"on");

plot(ax,sampleSizes, ...
    summaryRandom.Manip_Median,"-s");

plot(ax,sampleSizes, ...
    summaryRandom.Manip_P95,"-^");

plot(ax,sampleSizes, ...
    summarySpace.Manip_P05,"--o");

plot(ax,sampleSizes, ...
    summarySpace.Manip_Median,"--s");

plot(ax,sampleSizes, ...
    summarySpace.Manip_P95,"--^");

hold(ax,"off");

ax.XScale = "log";
ax.XTick = sampleSizes;

xlabel(ax,"Number of configurations");
ylabel(ax,"Manipulability");

title(ax,"Manipulability Convergence");

legend(ax, ...
    "Random P05","Random median","Random P95", ...
    "Space P05","Space median","Space P95", ...
    Location="best");

grid(ax,"on");

title(layout3,"Dexterity Statistics Convergence");

saveWorkspaceFigure(fig3,figDir, ...
    "P01L_Dexterity_Convergence");

%% 17. Figure 4 - Sampling method comparison

fig4 = figure( ...
    Color="white", ...
    Position=[100 100 1400 700]);

layout4 = tiledlayout(fig4,1,2, ...
    TileSpacing="compact", ...
    Padding="compact");

commonColorLimits = [
    min([sigmaRandom(:,3);sigmaSpace(:,3)]), ...
    max([sigmaRandom(:,3);sigmaSpace(:,3)])
];

ax1 = nexttile(layout4);

scatter3(ax1, ...
    positionRandom(:,1), ...
    positionRandom(:,2), ...
    positionRandom(:,3), ...
    7,sigmaRandom(:,3),"filled");

axis(ax1,"equal");
grid(ax1,"on");
view(ax1,135,25);

clim(ax1,commonColorLimits);
colormap(ax1,turbo);

xlabel(ax1,"X (m)");
ylabel(ax1,"Y (m)");
zlabel(ax1,"Z (m)");

title(ax1,"Uniform Random Sampling");

ax2 = nexttile(layout4);

scatter3(ax2, ...
    positionSpace(:,1), ...
    positionSpace(:,2), ...
    positionSpace(:,3), ...
    7,sigmaSpace(:,3),"filled");

axis(ax2,"equal");
grid(ax2,"on");
view(ax2,135,25);

clim(ax2,commonColorLimits);
colormap(ax2,turbo);

xlabel(ax2,"X (m)");
ylabel(ax2,"Y (m)");
zlabel(ax2,"Z (m)");

title(ax2,spaceMethodName);

colorbar(ax2);

title(layout4, ...
    "Sampling Method Comparison - TCP Dexterity");

saveWorkspaceFigure(fig4,figDir, ...
    "P01L_Method_Comparison");

%% 18. Save all sampled configuration data

methodColumn = [
    repmat("Uniform random",maxSamples,1)
    repmat(spaceMethodName,maxSamples,1)
];

sampleIndex = repmat((1:maxSamples)',2,1);

qAll = [qRandom;qSpace];

positionAll = [positionRandom;positionSpace];

sigmaAll = [sigmaRandom;sigmaSpace];

manipAll = [manipRandom;manipSpace];

sampleTable = table( ...
    methodColumn,sampleIndex, ...
    qAll(:,1),qAll(:,2),qAll(:,3), ...
    qAll(:,4),qAll(:,5),qAll(:,6),qAll(:,7), ...
    positionAll(:,1),positionAll(:,2),positionAll(:,3), ...
    sigmaAll(:,1),sigmaAll(:,2),sigmaAll(:,3), ...
    manipAll, ...
    VariableNames=[ ...
    "Method","SampleIndex", ...
    "J1_rad","J2_rad","J3_rad","J4_rad", ...
    "J5_rad","J6_rad","J7_rad", ...
    "TCP_X_m","TCP_Y_m","TCP_Z_m", ...
    "Sigma1","Sigma2","Sigma3", ...
    "Manipulability"]);

writetable(sampleTable, ...
    fullfile(dataDir,"P01L_Workspace_Sample_Dataset.csv"));

%% 19. Save complete MAT results

save(fullfile(dataDir, ...
    "P01L_Sampling_Convergence.mat"), ...
    "sampleSizes", ...
    "voxelSizes", ...
    "qRefFull", ...
    "qRandom", ...
    "qSpace", ...
    "positionRandom", ...
    "positionSpace", ...
    "sigmaRandom", ...
    "sigmaSpace", ...
    "manipRandom", ...
    "manipSpace", ...
    "summaryRandom", ...
    "summarySpace", ...
    "summaryTable", ...
    "sampleTable", ...
    "spaceMethodName", ...
    "useSobol", ...
    "T_F_TCP", ...
    "randomSeed", ...
    "spaceFillingSeed");

%% 20. Final summary

fprintf("\n========================================\n");
fprintf("STEP 01L - FINAL SUMMARY\n");
fprintf("========================================\n");

fprintf("Configurations per method: %d\n",maxSamples);

fprintf("Method 1: Uniform random\n");
fprintf("Method 2: %s\n",spaceMethodName);

fprintf("\nRandom sampling convergence:\n");

disp(summaryRandom(:, ...
    ["N","BoundaryChangeMaxPercent", ...
     "NewVoxel005mPercent", ...
     "SigmaQuantileChangeMaxPercent", ...
     "ManipQuantileChangeMaxPercent", ...
     "Converged"]));

fprintf("\nSpace-filling sampling convergence:\n");

disp(summarySpace(:, ...
    ["N","BoundaryChangeMaxPercent", ...
     "NewVoxel005mPercent", ...
     "SigmaQuantileChangeMaxPercent", ...
     "ManipQuantileChangeMaxPercent", ...
     "Converged"]));

fprintf("\nReference Jacobian validation: PASS\n");
fprintf("Reference TCP validation: PASS\n");

fprintf("\nStep 01L completed.\n");

%% =========================================================
% LOCAL FUNCTIONS
% ==========================================================

function [positions,singularValues,manipulability] = ...
    evaluateWorkspace(robotTCP,qSamples,qGripper)

    n = size(qSamples,1);

    positions = zeros(n,3);

    singularValues = zeros(n,3);

    manipulability = zeros(n,1);

    for i = 1:n

        qFull = [qSamples(i,:)';qGripper];

        % TCP forward kinematics

        T = getTransform(robotTCP,qFull,"panda_tcp");

        positions(i,:) = T(1:3,4)';

        % Full geometric Jacobian

        J = geometricJacobian( ...
            robotTCP,qFull,"panda_tcp");

        % Translation rows and seven arm joints

        Jp = J(4:6,1:7);

        s = svd(Jp,"econ");

        assert(numel(s)==3, ...
            "Unexpected position Jacobian dimensions.");

        singularValues(i,:) = s(:)';

        manipulability(i) = prod(s);

        if mod(i,1024)==0

            fprintf("Processed %d / %d\n",i,n);

        end

    end

end


function summary = summarizeSampling( ...
    methodName,sampleSizes,positions,sigmaMin, ...
    manipulability,gridOrigin,gridMaximum,voxelSizes, ...
    boundaryTolerance,newVoxelTolerance, ...
    dexterityTolerance,requiredPasses)

    nLevels = numel(sampleSizes);

    rows = cell(nLevels,1);

    globalSpan = gridMaximum-gridOrigin;

    previousPassStreak = 0;

    previousMin = [];
    previousMax = [];
    previousOccupancy = [];
    previousSigmaQuantiles = [];
    previousManipQuantiles = [];

    for k = 1:nLevels

        N = sampleSizes(k);

        P = positions(1:N,:);

        % Workspace boundaries

        currentMin = min(P,[],1);
        currentMax = max(P,[],1);

        % Voxel occupancy at three resolutions

        occupiedCounts = zeros(1,numel(voxelSizes));

        occupancyPercent = zeros(1,numel(voxelSizes));

        for j = 1:numel(voxelSizes)

            h = voxelSizes(j);

            voxelIndex = floor((P-gridOrigin)/h);

            occupiedCounts(j) = ...
                size(unique(voxelIndex,"rows"),1);

            possibleBins = ...
                ceil(globalSpan/h)+1;

            possibleCells = prod(possibleBins);

            occupancyPercent(j) = ...
                100*occupiedCounts(j)/possibleCells;

        end

        % Dexterity percentiles

        sigmaQ = localPercentiles( ...
            sigmaMin(1:N),[5 50 95]);

        manipQ = localPercentiles( ...
            manipulability(1:N),[5 50 95]);

        % First stage has no previous comparison.

        boundaryChange = NaN;
        newVoxelChange = NaN;
        sigmaChange = NaN;
        manipChange = NaN;

        convergencePass = false;

        if k > 1

            boundaryDeltas = abs([ ...
                currentMin-previousMin, ...
                currentMax-previousMax]);

            boundaryScales = [globalSpan globalSpan];

            boundaryChange = max( ...
                boundaryDeltas./max(boundaryScales,eps))*100;

            % Voxel resolution 0.05 m is the second resolution.

            newVoxelChange = ...
                100*(occupiedCounts(2)-previousOccupancy(2))/ ...
                max(previousOccupancy(2),1);

            sigmaChange = max( ...
                abs(sigmaQ-previousSigmaQuantiles)./ ...
                max(abs(previousSigmaQuantiles),1e-12))*100;

            manipChange = max( ...
                abs(manipQ-previousManipQuantiles)./ ...
                max(abs(previousManipQuantiles),1e-12))*100;

            convergencePass = ...
                boundaryChange < boundaryTolerance && ...
                newVoxelChange < newVoxelTolerance && ...
                sigmaChange < dexterityTolerance && ...
                manipChange < dexterityTolerance;

        end

        if convergencePass

            previousPassStreak = previousPassStreak+1;

        else

            previousPassStreak = 0;

        end

        converged = previousPassStreak >= requiredPasses;

        rows{k} = table( ...
            methodName,N, ...
            currentMin(1),currentMax(1), ...
            currentMin(2),currentMax(2), ...
            currentMin(3),currentMax(3), ...
            occupiedCounts(1),occupancyPercent(1), ...
            occupiedCounts(2),occupancyPercent(2), ...
            occupiedCounts(3),occupancyPercent(3), ...
            sigmaQ(1),sigmaQ(2),sigmaQ(3), ...
            manipQ(1),manipQ(2),manipQ(3), ...
            boundaryChange,newVoxelChange, ...
            sigmaChange,manipChange, ...
            convergencePass,previousPassStreak,converged, ...
            VariableNames=[ ...
            "Method","N", ...
            "MinX_m","MaxX_m", ...
            "MinY_m","MaxY_m", ...
            "MinZ_m","MaxZ_m", ...
            "OccupiedVoxels_0025m","OccupancyPercent_0025m", ...
            "OccupiedVoxels_0050m","OccupancyPercent_0050m", ...
            "OccupiedVoxels_0100m","OccupancyPercent_0100m", ...
            "SigmaMin_P05_m_per_rad", ...
            "SigmaMin_Median_m_per_rad", ...
            "SigmaMin_P95_m_per_rad", ...
            "Manip_P05","Manip_Median","Manip_P95", ...
            "BoundaryChangeMaxPercent", ...
            "NewVoxel005mPercent", ...
            "SigmaQuantileChangeMaxPercent", ...
            "ManipQuantileChangeMaxPercent", ...
            "ConvergencePass","ConsecutivePasses","Converged"]);

        previousMin = currentMin;
        previousMax = currentMax;

        previousOccupancy = occupiedCounts;

        previousSigmaQuantiles = sigmaQ;
        previousManipQuantiles = manipQ;

    end

    summary = vertcat(rows{:});

end


function values = localPercentiles(data,percentages)

    data = sort(data(:));

    n = numel(data);

    values = zeros(1,numel(percentages));

    for k = 1:numel(percentages)

        position = 1+(n-1)*percentages(k)/100;

        lowerIndex = floor(position);
        upperIndex = ceil(position);

        fraction = position-lowerIndex;

        values(k) = ...
            data(lowerIndex)*(1-fraction)+ ...
            data(upperIndex)*fraction;

    end

end


function U = localHalton(n,d)

    % Deterministic nested Halton sequence.
    % Used only if scrambled Sobol is unavailable.

    bases = [2 3 5 7 11 13 17];

    U = zeros(n,d);

    for j = 1:d

        base = bases(j);

        for i = 1:n

            index = i;

            factor = 1;

            value = 0;

            while index > 0

                factor = factor/base;

                value = value+factor*mod(index,base);

                index = floor(index/base);

            end

            U(i,j) = value;

        end

    end

end


function saveWorkspaceFigure(fig,figDir,fileName)

    % Hide axes toolbars before exporting.

    axHandles = findall(fig,"Type","axes");

    for k = 1:numel(axHandles)

        try
            axHandles(k).Toolbar.Visible = "off";
        catch
        end

    end

    try
        set(fig,"ToolBar","none","MenuBar","none");
    catch
    end

    drawnow;

    exportgraphics(fig, ...
        fullfile(figDir,fileName+".png"), ...
        Resolution=300);

    savefig(fig, ...
        fullfile(figDir,fileName+".fig"));

end
