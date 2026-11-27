
%% STEP 01G - PANDA END-EFFECTOR FRAME INSPECTION
% Project: Moving-Target Tracking using RL
% Purpose: Identify the flange, hand and fingertip-center TCP.
% MATLAB: R2025b

clear; clc; close all;

%% 1. Project setup

projectRoot = fileparts(fileparts(mfilename("fullpath")));

figureDir = fullfile(projectRoot, ...
    "results", "progress1", "figures");

dataDir = fullfile(projectRoot, ...
    "results", "progress1", "data");

if ~isfolder(figureDir), mkdir(figureDir); end
if ~isfolder(dataDir), mkdir(dataDir); end

%% 2. Load robot and configurations

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

qHome = homeConfiguration(robot);

referenceFile = fullfile(dataDir, ...
    "P01_Validated_Reference.mat");

assert(isfile(referenceFile), ...
    "Validated reference MAT file was not found.");

savedData = load(referenceFile,"qRef");

assert(isfield(savedData,"qRef"), ...
    "qRef was not found in the reference MAT file.");

qRef = savedData.qRef(:);
qHome = qHome(:);

assert(numel(qHome) == 9 && numel(qRef) == 9, ...
    "Expected seven arm joints and two gripper joints.");

configs = {qHome,qRef};
configNames = ["Home";"Reference"];

%% 3. Identify relevant bodies

bodyNames = [
    "panda_link7"
    "panda_link8"
    "panda_hand"
    "panda_leftfinger"
    "panda_rightfinger"
];

availableBodies = string(robot.BodyNames);

assert(all(ismember(bodyNames,availableBodies)), ...
    "One or more required Panda bodies are missing.");

nBodies = numel(bodyNames);
nConfigs = numel(configs);

% Body indices
iL7 = 1;
iL8 = 2;
iHand = 3;
iLeft = 4;
iRight = 5;

%% 4. Extract transformations relative to robot base

% Tbody(:,:,bodyIndex,configurationIndex)

Tbody = zeros(4,4,nBodies,nConfigs);

for c = 1:nConfigs

    for b = 1:nBodies

        Tbody(:,:,b,c) = getTransform( ...
            robot,configs{c},char(bodyNames(b)));

    end
end

%% 5. Create body transformation table

nRows = nBodies*nConfigs;

Configuration = strings(nRows,1);
Body = strings(nRows,1);

positionValues = zeros(nRows,3);
rotationValues = zeros(nRows,9);

row = 0;

rotationNames = [
    "R11","R12","R13", ...
    "R21","R22","R23", ...
    "R31","R32","R33"
];

for c = 1:nConfigs

    for b = 1:nBodies

        row = row+1;

        T = Tbody(:,:,b,c);

        R = T(1:3,1:3);
        p = T(1:3,4);

        Configuration(row) = configNames(c);
        Body(row) = bodyNames(b);

        positionValues(row,:) = p';

        rotationValues(row,:) = [
            R(1,1),R(1,2),R(1,3), ...
            R(2,1),R(2,2),R(2,3), ...
            R(3,1),R(3,2),R(3,3)
        ];

    end
end

positionTable = table( ...
    Configuration,Body, ...
    positionValues(:,1), ...
    positionValues(:,2), ...
    positionValues(:,3), ...
    VariableNames=["Configuration","Body", ...
    "X_m","Y_m","Z_m"]);

rotationTable = array2table( ...
    rotationValues, ...
    VariableNames=rotationNames);

bodyTable = [positionTable,rotationTable];

disp("=== END-EFFECTOR BODY TRANSFORMS ===");
disp(bodyTable);

writetable(bodyTable, ...
    fullfile(dataDir, ...
    "P01_EndEffector_BodyTransforms.csv"));

%% 6. Calculate relative transformations

% Relative transformation pairs

fromBodies = [
    "panda_link7"
    "panda_link8"
    "panda_hand"
    "panda_hand"
];

toBodies = [
    "panda_link8"
    "panda_hand"
    "panda_leftfinger"
    "panda_rightfinger"
];

nPairs = numel(fromBodies);

Trelative = zeros(4,4,nPairs,nConfigs);

relativeData = zeros(nPairs*nConfigs,3);

relativeConfig = strings(nPairs*nConfigs,1);
relativeFrom = strings(nPairs*nConfigs,1);
relativeTo = strings(nPairs*nConfigs,1);

row = 0;

for c = 1:nConfigs

    for k = 1:nPairs

        row = row+1;

        fromIndex = find(bodyNames == fromBodies(k));
        toIndex = find(bodyNames == toBodies(k));

        Tfrom = Tbody(:,:,fromIndex,c);
        Tto = Tbody(:,:,toIndex,c);

        % Transformation from source body to destination body
        Trelative(:,:,k,c) = Tfrom \ Tto;

        T = Trelative(:,:,k,c);

        relativeConfig(row) = configNames(c);
        relativeFrom(row) = fromBodies(k);
        relativeTo(row) = toBodies(k);

        relativeData(row,:) = T(1:3,4)';

    end
end

relativeTable = table( ...
    relativeConfig,relativeFrom,relativeTo, ...
    relativeData(:,1), ...
    relativeData(:,2), ...
    relativeData(:,3), ...
    VariableNames=["Configuration","FromBody", ...
    "ToBody","X_m","Y_m","Z_m"]);

disp("=== RELATIVE BODY TRANSFORMS ===");
disp(relativeTable);

writetable(relativeTable, ...
    fullfile(dataDir, ...
    "P01_EndEffector_RelativeTransforms.csv"));

%% 7. Verify fixed transformations

% Link7 -> Link8 and Link8 -> Hand should be fixed.
% Finger transforms relative to Hand can change.

fixedNames = [
    "panda_link7 -> panda_link8"
    "panda_link8 -> panda_hand"
];

fixedErrors = zeros(2,1);

for k = 1:2

    fixedErrors(k) = norm( ...
        Trelative(:,:,k,1)-Trelative(:,:,k,2), ...
        "fro");

end

fixedTable = table( ...
    fixedNames,fixedErrors, ...
    VariableNames=["FixedTransform","FrobeniusError"]);

disp("=== FIXED TRANSFORM CONSISTENCY ===");
disp(fixedTable);

if max(fixedErrors) < 1e-10
    disp("PASS: Fixed transformations are configuration-independent.");
else
    warning("Unexpected change in a fixed transformation.");
end

%% 8. Manufacturer-defined TCP transformation

% Franka handbook, October 2018, page 46.
% Transformation from flange to fingertip-center reference.
%
% Use exact sqrt(1/2) instead of rounded 0.707.

c45 = sqrt(0.5);

T_F_TCP = [
     c45  c45  0  0
    -c45  c45  0  0
      0    0   1  0.1034
      0    0   0  1
];

% Verify rotation matrix
R_F_TCP = T_F_TCP(1:3,1:3);

assert(norm(R_F_TCP'*R_F_TCP-eye(3),"fro") < 1e-12, ...
    "Manufacturer rotation matrix is not orthonormal.");

%% 9. Calculate TCP and fingertip-frame midpoint

tcpPositions = zeros(nConfigs,3);
fingerMidpoints = zeros(nConfigs,3);
midpointOffsets = zeros(nConfigs,3);

fingerSeparation = zeros(nConfigs,1);
gripperPositions = zeros(nConfigs,2);

handToTCP = zeros(4,4,nConfigs);

for c = 1:nConfigs

    % Base-to-flange transformation
    T_B_F = Tbody(:,:,iL8,c);

    % Base-to-TCP transformation
    T_B_TCP = T_B_F*T_F_TCP;

    tcpPositions(c,:) = T_B_TCP(1:3,4)';

    % Finger body-frame origins
    pLeft = Tbody(1:3,4,iLeft,c);
    pRight = Tbody(1:3,4,iRight,c);

    % Diagnostic midpoint between finger frame origins
    fingerMidpoints(c,:) = ...
        ((pLeft+pRight)/2)';

    % Difference between diagnostic midpoint and TCP
    midpointOffsets(c,:) = ...
        fingerMidpoints(c,:)-tcpPositions(c,:);

    fingerSeparation(c) = norm(pLeft-pRight);

    % Gripper joint positions
    gripperPositions(c,:) = configs{c}(8:9)';

    % Hand-body frame to manufacturer TCP
    T_F_Hand = Tbody(:,:,iL8,c) \ ...
        Tbody(:,:,iHand,c);

    handToTCP(:,:,c) = T_F_Hand \ T_F_TCP;

end

%% 10. TCP summary table

tcpTable = table( ...
    configNames, ...
    gripperPositions(:,1), ...
    gripperPositions(:,2), ...
    tcpPositions(:,1), ...
    tcpPositions(:,2), ...
    tcpPositions(:,3), ...
    fingerMidpoints(:,1), ...
    fingerMidpoints(:,2), ...
    fingerMidpoints(:,3), ...
    midpointOffsets(:,1), ...
    midpointOffsets(:,2), ...
    midpointOffsets(:,3), ...
    fingerSeparation, ...
    VariableNames=[ ...
    "Configuration", ...
    "LeftFinger_q","RightFinger_q", ...
    "TCP_X","TCP_Y","TCP_Z", ...
    "FingerOriginMid_X","FingerOriginMid_Y", ...
    "FingerOriginMid_Z", ...
    "MidpointOffset_X","MidpointOffset_Y", ...
    "MidpointOffset_Z", ...
    "FingerOriginSeparation"]);

disp("=== TCP AND FINGER MIDPOINT RESULTS ===");
disp(tcpTable);

disp("=== HAND FRAME TO MANUFACTURER TCP ===");

for c = 1:nConfigs

    fprintf("\n%s configuration:\n",configNames(c));

    disp(handToTCP(:,:,c));

end

writetable(tcpTable, ...
    fullfile(dataDir, ...
    "P01_TCP_Candidates.csv"));

%% 11. Visualize end-effector points on actual robot

fig = figure( ...
    Color="white", ...
    Position=[50 100 1450 750]);

layout = tiledlayout(fig,1,2, ...
    TileSpacing="compact", ...
    Padding="compact");

for c = 1:nConfigs

    ax = nexttile(layout);

    show(robot,configs{c}, ...
        Parent=ax, ...
        Visuals="on", ...
        Collisions="off", ...
        Frames="off");

    hold(ax,"on");

    % Flange
    pF = Tbody(1:3,4,iL8,c);

    % Hand
    pH = Tbody(1:3,4,iHand,c);

    % Finger origins
    pL = Tbody(1:3,4,iLeft,c);
    pR = Tbody(1:3,4,iRight,c);

    % Midpoint of finger-frame origins
    pM = fingerMidpoints(c,:)';

    % Manufacturer TCP
    pT = tcpPositions(c,:)';

    hF = scatter3(ax,pF(1),pF(2),pF(3), ...
        100,"k","s","filled");

    hH = scatter3(ax,pH(1),pH(2),pH(3), ...
        90,[0 0.3 1],"d","filled");

    hL = scatter3(ax,pL(1),pL(2),pL(3), ...
        85,[0 0.7 0.8],"o","filled");

    hR = scatter3(ax,pR(1),pR(2),pR(3), ...
        85,[0.8 0.2 0.8],"o","filled");

    hM = scatter3(ax,pM(1),pM(2),pM(3), ...
        100,[1 0.5 0],"d","filled");

    hT = scatter3(ax,pT(1),pT(2),pT(3), ...
        130,[0 0.65 0],"p","filled");

    % Finger-origin midpoint diagnostic
    plot3(ax, ...
        [pL(1),pR(1)], ...
        [pL(2),pR(2)], ...
        [pL(3),pR(3)], ...
        "k--",LineWidth=1.5);

    % Flange-to-TCP vector
    plot3(ax, ...
        [pF(1),pT(1)], ...
        [pF(2),pT(2)], ...
        [pF(3),pT(3)], ...
        "g-",LineWidth=2);

    title(ax,configNames(c)+" Configuration");

    xlabel(ax,"X (m)");
    ylabel(ax,"Y (m)");
    zlabel(ax,"Z (m)");

    axis(ax,"equal");
    grid(ax,"on");
    view(ax,135,25);

    legend(ax, ...
        [hF,hH,hL,hR,hM,hT], ...
        {"Flange","Hand origin", ...
        "Left finger origin","Right finger origin", ...
        "Finger-origin midpoint","Manufacturer TCP"}, ...
        Location="best",FontSize=8);

    hold(ax,"off");

end

title(layout, ...
    "Panda - End-Effector and TCP Inspection");

exportgraphics(fig, ...
    fullfile(figureDir, ...
    "P01_EndEffector_TCP_Inspection.png"), ...
    Resolution=300);

savefig(fig, ...
    fullfile(figureDir, ...
    "P01_EndEffector_TCP_Inspection.fig"));

%% 12. Save complete inspection data

save(fullfile(dataDir, ...
    "P01_EndEffector_Inspection.mat"), ...
    "robot","qHome","qRef", ...
    "bodyNames","Tbody","Trelative", ...
    "T_F_TCP","handToTCP", ...
    "bodyTable","relativeTable", ...
    "fixedTable","tcpTable", ...
    "tcpPositions","fingerMidpoints", ...
    "midpointOffsets","fingerSeparation");

%% 13. Final summary

disp("======================================");
disp("STEP 01G - INSPECTION COMPLETED");
disp("======================================");

fprintf("Home gripper positions: %.4f, %.4f\n", ...
    gripperPositions(1,1),gripperPositions(1,2));

fprintf("Reference gripper positions: %.4f, %.4f\n", ...
    gripperPositions(2,1),gripperPositions(2,2));

fprintf("Maximum fixed-transform error: %.3e\n", ...
    max(fixedErrors));

disp("TCP coordinates:");
disp(tcpPositions);

disp("Finger-frame-origin midpoints:");
disp(fingerMidpoints);

disp("All inspection files saved successfully.");
