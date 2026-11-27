
%% STEP 01D - TEST J6 AND J7 CONFIGURATIONS
clear; clc; close all;

%% Project setup
root = fileparts(fileparts(mfilename("fullpath")));
addpath(fullfile(root, "src", "robot"));

dataDir = fullfile(root, "results", "progress1", "data");
figDir = fullfile(root, "results", "progress1", "figures");

if ~isfolder(dataDir), mkdir(dataDir); end
if ~isfolder(figDir), mkdir(figDir); end

%% Load robot
robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

qBase = homeConfiguration(robot);
qBase(8:9) = 0.02;  % Fixed open gripper

%% Obtain joint limits
lim6 = getBody(robot, "panda_link6").Joint.PositionLimits;
lim7 = getBody(robot, "panda_link7").Joint.PositionLimits;

% Test 11 values per joint, inside the limits
values6 = linspace(lim6(1)+0.05, lim6(2)-0.05, 11);
values7 = linspace(lim7(1)+0.05, lim7(2)-0.05, 11);

results = [];

%% Search configurations
for j6 = values6
    for j7 = values7

        q = qBase;
        q(6) = j6;
        q(7) = j7;

        [pairs, ~] = listSelfCollisionPairs(robot, q);

        % Known fixed-assembly pair:
        % Exclude from ranking ONLY, not from collision checks.
        fixedPair = ...
            (pairs.BodyA == "panda_link7" & ...
             pairs.BodyB == "panda_hand") | ...
            (pairs.BodyB == "panda_link7" & ...
             pairs.BodyA == "panda_hand");

        remainingCount = sum(~fixedPair);

        results(end+1,:) = [j6, j7, ...
            height(pairs), remainingCount];
    end
end

%% Rank tested configurations
T = array2table(results, VariableNames= ...
    ["J6_rad", "J7_rad", ...
     "TotalCollisions", "OtherCollisions"]);

T = sortrows(T, ["OtherCollisions", "TotalCollisions"]);

disp("=== BEST TESTED CONFIGURATIONS ===");
disp(T(1:min(10,height(T)),:));

writetable(T, fullfile(dataDir, ...
    "P01_Wrist_Configuration_Search.csv"));

%% Visualize best diagnostic candidate
qCandidate = qBase;
qCandidate(6) = T.J6_rad(1);
qCandidate(7) = T.J7_rad(1);

fig = figure(Color="white");
ax = axes(Parent=fig);

show(robot, qCandidate, Parent=ax, ...
    Visuals="on", Collisions="off", Frames="off");

ax.Color = "white";
axis(ax, "equal");
grid(ax, "on");
view(ax, 135, 25);
title(ax, "Best Tested Wrist Configuration");

exportgraphics(fig, fullfile(figDir, ...
    "P01_Wrist_Candidate.png"), Resolution=300);

save(fullfile(dataDir, ...
    "P01_Wrist_Candidate.mat"), "qCandidate");
    
disp("Candidate joint configuration:");
disp(qCandidate);
