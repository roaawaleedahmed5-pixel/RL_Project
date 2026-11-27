
%% STEP 01E - VALIDATE REFERENCE CONFIGURATION
% Project: Franka Moving-Target Tracking RL
% MATLAB R2025b

clear; clc; close all;

%% 1. Project setup
root = fileparts(fileparts(mfilename("fullpath")));
addpath(fullfile(root, "src", "robot"));

figDir = fullfile(root, "results", "progress1", "figures");
dataDir = fullfile(root, "results", "progress1", "data");

if ~isfolder(figDir), mkdir(figDir); end
if ~isfolder(dataDir), mkdir(dataDir); end

%% 2. Load original model and home configuration
robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

qOriginal = homeConfiguration(robot);

%% 3. Define proposed reference
qRef = qOriginal;

qRef(6) = 1.8675;
qRef(7) = 0;
qRef(8:9) = 0.02;

%% 4. Verify all joint limits
bodyNames = [ ...
    "panda_link1", "panda_link2", ...
    "panda_link3", "panda_link4", ...
    "panda_link5", "panda_link6", ...
    "panda_link7", ...
    "panda_leftfinger", "panda_rightfinger"];

lower = zeros(9,1);
upper = zeros(9,1);

for k = 1:9
    body = getBody(robot, bodyNames(k));
    limits = body.Joint.PositionLimits;

    lower(k) = limits(1);
    upper(k) = limits(2);
end

withinLimits = ...
    qRef >= lower - 1e-9 & ...
    qRef <= upper + 1e-9;

jointTable = table( ...
    bodyNames', qOriginal, qRef, ...
    lower, upper, withinLimits, ...
    VariableNames=["Body", "Original", "Reference", ...
                   "LowerLimit", "UpperLimit", "Valid"]);

disp("=== JOINT LIMIT VALIDATION ===");
disp(jointTable);

writetable(jointTable, fullfile(dataDir, ...
    "P01_Reference_Joint_Validation.csv"));

%% 5. Check raw collisions
[rawPairs, rawCollision] = ...
    listSelfCollisionPairs(robot, qRef);

disp("=== RAW COLLISION PAIRS ===");
disp(rawPairs);

%% 6. Verify fixed relative transformation
TOriginal = getTransform(robot, qOriginal, ...
    "panda_hand", "panda_link7");

TReference = getTransform(robot, qRef, ...
    "panda_hand", "panda_link7");

transformDifference = ...
    norm(TOriginal - TReference, "fro");

fprintf("Rigid transform difference: %.3e\n", ...
    transformDifference);

%% 7. Apply documented exclusions
skipPairs = pandaCollisionSkipPairs(robot);

[remainingPairs, effectiveCollision] = ...
    listSelfCollisionPairs(robot, qRef, skipPairs);

disp("=== REMAINING COLLISIONS ===");
disp(remainingPairs);

%% 8. Final validation
validReference = ...
    all(withinLimits) && ...
    ~effectiveCollision && ...
    transformDifference < 1e-9;

fprintf("\n=== VALIDATION SUMMARY ===\n");
fprintf("Joint limits valid: %d\n", all(withinLimits));
fprintf("Raw collision detected: %d\n", rawCollision);
fprintf("Remaining collision: %d\n", effectiveCollision);
fprintf("Valid reference: %d\n", validReference);

if validReference
    disp("PASS: Reference configuration validated.");
else
    warning("FAIL: Reference configuration is not validated.");
end

%% 9. Visualize reference
fig = figure( ...
    Color="white", ...
    Position=[100 100 1100 800]);

ax = axes(Parent=fig);

show(robot, qRef, ...
    Parent=ax, ...
    Visuals="on", ...
    Collisions="off", ...
    Frames="off");

ax.Color = "white";
axis(ax, "equal");
grid(ax, "on");
view(ax, 135, 25);

title(ax, "Franka Panda - Validated Reference", ...
    Color="black");

drawnow;

exportgraphics(fig, fullfile(figDir, ...
    "P01_Validated_Reference.png"), ...
    Resolution=300);

savefig(fig, fullfile(figDir, ...
    "P01_Validated_Reference.fig"));

%% 10. Save complete validation results
writetable(rawPairs, fullfile(dataDir, ...
    "P01_Reference_Raw_Collisions.csv"));

writetable(remainingPairs, fullfile(dataDir, ...
    "P01_Reference_Remaining_Collisions.csv"));

save(fullfile(dataDir, ...
    "P01_Validated_Reference.mat"), ...
    "qOriginal", "qRef", "skipPairs", ...
    "validReference", "transformDifference", ...
    "rawPairs", "remainingPairs", "jointTable");

disp("Step 01E completed.");
