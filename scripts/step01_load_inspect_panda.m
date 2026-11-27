
%% STEP 01 - FRANKA PANDA MODEL INSPECTION
% Project: Moving-Target Tracking using RL
% Purpose: Load, visualize and inspect the robot.
% MATLAB: R2025b

clear; clc; close all;

%% 1. Project directories
projectRoot = fileparts(fileparts(mfilename("fullpath")));

figureDir = fullfile(projectRoot, ...
    "results", "progress1", "figures");

dataDir = fullfile(projectRoot, ...
    "results", "progress1", "data");

% Create output directories automatically
if ~isfolder(figureDir)
    mkdir(figureDir);
end

if ~isfolder(dataDir)
    mkdir(dataDir);
end

%% 2. Load robot model
robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

qHome = homeConfiguration(robot);

%% 3. Visualize home configuration
fig = figure( ...
    Name="Franka Panda - Home Configuration", ...
    Color="white", ...
    Position=[100 100 1000 700]);

ax = axes(Parent=fig);

show(robot, qHome, ...
    Parent=ax, ...
    Frames="off", ...
    Visuals="on");

axis(ax, "equal");
view(ax, 135, 25);
title(ax, "Franka Panda - Home Configuration");

drawnow;

%% 4. Save figure for Progress 1 report
exportgraphics(ax, ...
    fullfile(figureDir, "P01_Home_Robot.png"), ...
    Resolution=300);

savefig(fig, ...
    fullfile(figureDir, "P01_Home_Robot.fig"));

%% 5. Inspect robot structure
disp("=== ROBOT MODEL ===");
disp(robot);

disp("=== BODY NAMES ===");
disp(robot.BodyNames');

disp("=== KINEMATIC STRUCTURE ===");
detailsText = evalc("showdetails(robot)");
disp(detailsText);

disp("=== NUMBER OF MOVABLE JOINTS ===");
disp(numel(qHome));

disp("=== HOME JOINT ANGLES (rad) ===");
disp(qHome);


%% 6. Save arm home configuration

% Seven arm joints
qHomeArm = qHome(1:7);

% Two fixed gripper positions
qGripperFixed = qHome(8:9);

jointIndex = (1:7)';

homeTable = table(jointIndex, qHomeArm, ...
    VariableNames=["JointIndex", "HomeAngle_rad"]);

writetable(homeTable, ...
    fullfile(dataDir, "P01_Home_Joint_Angles.csv"));

disp("Arm DOF: 7");
disp("Fixed gripper positions:");
disp(qGripperFixed);


disp("Step 01 completed. Figures and data saved.");
