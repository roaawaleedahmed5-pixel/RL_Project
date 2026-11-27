
%% STEP 01B - VERIFY HOME CONFIGURATION COLLISION

clear; clc; close all;

%% Directories
projectRoot = fileparts(fileparts(mfilename("fullpath")));
dataDir = fullfile(projectRoot, ...
    "results", "progress1", "data");

if ~isfolder(dataDir)
    mkdir(dataDir);
end

%% Load robot
robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

qHome = homeConfiguration(robot);

%% Inspect collision geometries
nShapes = numel(robot.Base.Collisions);

for i = 1:robot.NumBodies
    nShapes = nShapes + numel(robot.Bodies{i}.Collisions);
end

fprintf("Collision geometries: %d\n", nShapes);

%% Check self-collision
[isColliding, sepDist] = checkCollision( ...
    robot, qHome, ...
    Exhaustive="on", ...
    SkippedSelfCollisions="parent");

fprintf("Home self-collision: %d\n", isColliding);

%% Identify colliding body pairs
names = [robot.BodyNames, {robot.Base.Name}];

[row, col] = find(triu(isnan(sepDist), 1));

reportFile = fullfile(dataDir, ...
    "P01_Home_Collision_Report.txt");

fid = fopen(reportFile, "w");

fprintf(fid, "Franka Panda Home Collision Check\n");
fprintf(fid, "Collision geometries: %d\n", nShapes);
fprintf(fid, "Self-collision detected: %d\n\n", isColliding);

for k = 1:numel(row)
    pairText = sprintf("%s <--> %s", ...
        names{row(k)}, names{col(k)});

    disp(pairText);
    fprintf(fid, "%s\n", pairText);
end

fclose(fid);

disp("Collision report saved.");
