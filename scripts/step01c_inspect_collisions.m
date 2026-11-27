
%% STEP 01C - COLLISION GEOMETRY INSPECTION
clear; clc; close all;

%% 1. Project setup
root = fileparts(fileparts(mfilename("fullpath")));
addpath(fullfile(root, "src", "robot"));

figDir = fullfile(root, "results", "progress1", "figures");
dataDir = fullfile(root, "results", "progress1", "data");

if ~isfolder(figDir), mkdir(figDir); end
if ~isfolder(dataDir), mkdir(dataDir); end

%% 2. Load robot
robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

qClosed = homeConfiguration(robot);
qOpen = qClosed;

%% 3. Open gripper within its joint limits
% Diagnostic opening, not the final project setting.

fingerNames = ["panda_leftfinger", "panda_rightfinger"];

for k = 1:2
    body = getBody(robot, fingerNames(k));
    limits = body.Joint.PositionLimits;

    desiredOpening = 0.02; % metres per finger joint

    qOpen(7+k) = min(max(desiredOpening, ...
        limits(1)), limits(2));
end

fprintf("Closed finger positions: %.4f, %.4f m\n", ...
    qClosed(8), qClosed(9));

fprintf("Open finger positions: %.4f, %.4f m\n", ...
    qOpen(8), qOpen(9));

%% 4. Compare collision checks
[pairsClosed, collClosed] = ...
    listSelfCollisionPairs(robot, qClosed);

[pairsOpen, collOpen] = ...
    listSelfCollisionPairs(robot, qOpen);

disp("=== CLOSED GRIPPER COLLISIONS ===");
disp(pairsClosed);

disp("=== OPEN GRIPPER COLLISIONS ===");
disp(pairsOpen);

fprintf("Closed collision flag: %d\n", collClosed);
fprintf("Open collision flag: %d\n", collOpen);

%% 5. Save diagnostic table
pairsClosed.State = repmat("Closed", height(pairsClosed), 1);
pairsOpen.State = repmat("Open", height(pairsOpen), 1);

collisionTable = [pairsClosed; pairsOpen];

writetable(collisionTable, ...
    fullfile(dataDir, "P01_Collision_Comparison.csv"));

%% 6. Visualize collision geometry
configs = {qClosed, qOpen};
labels = ["Closed", "Open"];

for k = 1:2
    fig = figure(Color="white", ...
        Position=[100 100 1000 750]);

    ax = axes(Parent=fig);

    show(robot, configs{k}, ...
        Parent=ax, ...
        Visuals="off", ...
        Collisions="on", ...
        Frames="off");

    ax.Color = "white";
    axis(ax, "equal");
    view(ax, 135, 25);
    grid(ax, "on");

    title(ax, "Panda Collision Geometry - " + labels(k));

    drawnow;

    filename = "P01_Collision_" + labels(k);

    exportgraphics(fig, ...
        fullfile(figDir, filename + ".png"), ...
        Resolution=300);

    savefig(fig, fullfile(figDir, filename + ".fig"));
end

%% 7. Save configurations
save(fullfile(dataDir, "P01_Collision_Test.mat"), ...
    "qClosed", "qOpen", "pairsClosed", "pairsOpen");

disp("Collision inspection completed.");
