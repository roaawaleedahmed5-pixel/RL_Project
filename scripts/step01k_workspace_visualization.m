
%% STEP 01K - ORGANIZED PANDA WORKSPACE VISUALIZATION
% Project: Moving-Target Tracking using RL
% MATLAB: R2025b
% Reuse Step 01J results without recalculating kinematics.

clear; clc; close all;

%% 1. Project directories

root = fileparts(fileparts(mfilename("fullpath")));

dataDir = fullfile(root, "results", "progress1", "data");
figDir = fullfile(root, "results", "progress1", "figures");

if ~isfolder(figDir), mkdir(figDir); end

%% 2. Load the existing workspace results

inputFile = fullfile(dataDir, ...
    "P01J_Workspace_Singularity_Samples.csv");

assert(isfile(inputFile), "Step 01J dataset not found.");

D = readtable(inputFile);

required = [
    "TCP_X_m","TCP_Y_m","TCP_Z_m", ...
    "SigmaMin","Manipulability", ...
    "CollisionChecked","SelfCollision"
];

assert(all(ismember(required,string(D.Properties.VariableNames))), ...
    "Required columns are missing from Step 01J.");

x = D.TCP_X_m;
y = D.TCP_Y_m;
z = D.TCP_Z_m;

sigma = D.SigmaMin;
manip = D.Manipulability;

checked = logical(D.CollisionChecked);
colliding = logical(D.SelfCollision);

assert(all(isfinite([x y z sigma manip]),"all"), ...
    "Workspace data contains invalid values.");

assert(~any(colliding & ~checked), ...
    "Collision labels found on unchecked samples.");

fprintf("Loaded %d workspace samples.\n",height(D));

%% 3. Define the Cartesian voxel grid

voxelSize = 0.05;  % Metres

xEdges = floor(min(x)/voxelSize)*voxelSize : ...
    voxelSize : ceil(max(x)/voxelSize)*voxelSize + voxelSize;

yEdges = floor(min(y)/voxelSize)*voxelSize : ...
    voxelSize : ceil(max(y)/voxelSize)*voxelSize + voxelSize;

zEdges = floor(min(z)/voxelSize)*voxelSize : ...
    voxelSize : ceil(max(z)/voxelSize)*voxelSize + voxelSize;

bx = discretize(x,xEdges);
by = discretize(y,yEdges);
bz = discretize(z,zEdges);

assert(all(isfinite([bx by bz]),"all"), ...
    "Some samples were not assigned to voxels.");

% Group samples by their three-dimensional voxel index.
[voxelIndices,~,group] = unique([bx by bz],"rows");

nVoxels = size(voxelIndices,1);

%% 4. Aggregate workspace measurements

sampleCount = accumarray(group,1,[nVoxels 1]);

medianSigma = accumarray( ...
    group,sigma,[nVoxels 1],@median);

minimumSigma = accumarray( ...
    group,sigma,[nVoxels 1],@min);

medianManip = accumarray( ...
    group,manip,[nVoxels 1],@median);

checkedCount = accumarray( ...
    group,double(checked),[nVoxels 1]);

collisionCount = accumarray( ...
    group,double(checked & colliding),[nVoxels 1]);

clearCount = checkedCount-collisionCount;
untestedCount = sampleCount-checkedCount;

% Convert voxel indices into centre coordinates.
vx = (xEdges(voxelIndices(:,1)) + ...
      xEdges(voxelIndices(:,1)+1))'/2;

vy = (yEdges(voxelIndices(:,2)) + ...
      yEdges(voxelIndices(:,2)+1))'/2;

vz = (zEdges(voxelIndices(:,3)) + ...
      zEdges(voxelIndices(:,3)+1))'/2;

assert(sum(sampleCount)==height(D), ...
    "Voxel aggregation lost some samples.");

voxelTable = table( ...
    vx,vy,vz,sampleCount, ...
    medianSigma,minimumSigma,medianManip, ...
    checkedCount,clearCount,collisionCount,untestedCount, ...
    VariableNames=[ ...
    "X_m","Y_m","Z_m","SampleCount", ...
    "MedianSigmaMin","MinimumSigmaMin", ...
    "MedianManipulability", ...
    "CollisionCheckedCount","CollisionFreeSampleCount", ...
    "CollidingSampleCount","UntestedSampleCount"]);

writetable(voxelTable,fullfile(dataDir, ...
    "P01K_Voxel_Workspace.csv"));

%% 5. Figure 1 - Three-dimensional voxel representation

fig1 = figure(Color="white", ...
    Position=[100 100 1250 850]);

ax1 = axes(Parent=fig1);

% Sample count controls marker size.
markerSize = 12 + 8*sqrt(sampleCount);

scatter3(ax1,vx,vy,vz,markerSize,medianSigma,"filled");

hold(ax1,"on");

% The first sample in Step 01J is the reference configuration.
scatter3(ax1,x(1),y(1),z(1), ...
    140,"k","p","filled");

hold(ax1,"off");

colormap(ax1,turbo);

cb = colorbar(ax1);
cb.Label.String = "Median minimum singular value (m/rad)";

xlabel(ax1,"X (m)");
ylabel(ax1,"Y (m)");
zlabel(ax1,"Z (m)");

title(ax1,"Panda - Sampled Workspace Voxels");

axis(ax1,"equal");
grid(ax1,"on");
view(ax1,135,25);

ax1.Toolbar.Visible = "off";

saveWorkspaceFigure(fig1,figDir, ...
    "P01K_3D_Voxel_Workspace");

%% 6. Figure 2 - Five horizontal workspace slices

sliceHeights = [0.2 0.4 0.6 0.8 1.0];
sliceHalfWidth = 0.05;

nx = numel(xEdges)-1;
ny = numel(yEdges)-1;

xCenters = (xEdges(1:end-1)+xEdges(2:end))/2;
yCenters = (yEdges(1:end-1)+yEdges(2:end))/2;

fig2 = figure(Color="white", ...
    Position=[100 100 1400 850]);

layout = tiledlayout(fig2,2,3, ...
    TileSpacing="compact",Padding="compact");

globalLimits = [min(sigma),max(sigma)];

sliceCounts = zeros(numel(sliceHeights),1);
occupiedCells = zeros(numel(sliceHeights),1);

for k = 1:numel(sliceHeights)

    z0 = sliceHeights(k);

    % Include samples within +/- 5 cm of this height.
    inSlice = abs(z-z0) <= sliceHalfWidth;

    sliceCounts(k) = sum(inSlice);

    % Convert each XY voxel index into a linear grid index.
    flatIndex = sub2ind([nx ny], ...
        bx(inSlice),by(inSlice));

    % Empty XY cells remain NaN.
    heatVector = accumarray( ...
        flatIndex,sigma(inSlice),[nx*ny 1], ...
        @median,NaN);

    heatMap = reshape(heatVector,[nx ny])';

    occupiedCells(k) = sum(~isnan(heatMap),"all");

    ax = nexttile(layout);

    img = imagesc(ax,xCenters,yCenters,heatMap);

    % Empty cells are transparent, not assumed unreachable.
    img.AlphaData = double(~isnan(heatMap));

    ax.Color = "white";
    ax.YDir = "normal";

    colormap(ax,turbo);
    clim(ax,globalLimits);

    axis(ax,"image");
    grid(ax,"on");

    xlabel(ax,"X (m)");
    ylabel(ax,"Y (m)");

    title(ax,sprintf( ...
        "Z = %.1f m | %d samples", ...
        z0,sliceCounts(k)));

    ax.Toolbar.Visible = "off";

    if k == numel(sliceHeights)
        cb = colorbar(ax);
        cb.Label.String = "Median sigma min (m/rad)";
    end

end

% Sixth tile contains interpretation notes.
axInfo = nexttile(layout);
axis(axInfo,"off");

text(axInfo,0.05,0.90, ...
    "Workspace slice interpretation", ...
    Units="normalized", ...
    FontWeight="bold",FontSize=12);

text(axInfo,0.05,0.70, ...
    "Colored cell: TCP samples exist", ...
    Units="normalized");

text(axInfo,0.05,0.55, ...
    "White cell: no samples observed", ...
    Units="normalized");

text(axInfo,0.05,0.40, ...
    "Slices are 0.10 m thick", ...
    Units="normalized");

text(axInfo,0.05,0.25, ...
    "Color scale is shared across slices", ...
    Units="normalized");

title(layout,"Panda - Horizontal Workspace Dexterity Maps");

saveWorkspaceFigure(fig2,figDir, ...
    "P01K_XY_Workspace_Slices");

%% 7. Figure 3 - Collision classification

fig3 = figure(Color="white", ...
    Position=[100 100 1200 850]);

ax3 = axes(Parent=fig3);
hold(ax3,"on");

unknown = ~checked;
safe = checked & ~colliding;
collision = checked & colliding;

hUnknown = scatter3(ax3, ...
    x(unknown),y(unknown),z(unknown), ...
    7,[0.75 0.75 0.75],".");

hSafe = scatter3(ax3, ...
    x(safe),y(safe),z(safe), ...
    20,[0.1 0.6 0.3],"filled");

hCollision = scatter3(ax3, ...
    x(collision),y(collision),z(collision), ...
    35,[0.85 0.15 0.15],"x",LineWidth=1.3);

legend(ax3,[hUnknown hSafe hCollision], ...
    {"Not checked", ...
     "Checked: no collision", ...
     "Checked: self-collision"}, ...
    Location="best");

xlabel(ax3,"X (m)");
ylabel(ax3,"Y (m)");
zlabel(ax3,"Z (m)");

title(ax3,"Panda - Sampled Collision Classification");

axis(ax3,"equal");
grid(ax3,"on");
view(ax3,135,25);

ax3.Toolbar.Visible = "off";

hold(ax3,"off");

saveWorkspaceFigure(fig3,figDir, ...
    "P01K_Collision_Classification");

%% 8. Save slice statistics

sliceTable = table( ...
    sliceHeights(:),sliceCounts,occupiedCells, ...
    VariableNames=["SliceHeight_m", ...
    "SampleCount","OccupiedXYCells"]);

writetable(sliceTable,fullfile(dataDir, ...
    "P01K_Workspace_Slices.csv"));

%% 9. Save complete output

save(fullfile(dataDir,"P01K_Workspace_Maps.mat"), ...
    "voxelSize","voxelTable", ...
    "sliceTable","sliceHalfWidth", ...
    "xEdges","yEdges","zEdges");

%% 10. Summary

fprintf("\n=== STEP 01K - WORKSPACE VISUALIZATION ===\n");

fprintf("Input samples: %d\n",height(D));
fprintf("Occupied sampled voxels: %d\n",nVoxels);
fprintf("Voxel size: %.3f m\n",voxelSize);

fprintf("Collision-checked samples: %d\n",sum(checked));
fprintf("Checked without collision: %d\n",sum(safe));
fprintf("Checked with collision: %d\n",sum(collision));
fprintf("Untested samples: %d\n",sum(unknown));

disp("=== SLICE STATISTICS ===");
disp(sliceTable);

disp("Step 01K completed.");

%% Local function - save figures consistently

function saveWorkspaceFigure(fig,figDir,fileName)

    drawnow;

    exportgraphics(fig, ...
        fullfile(figDir,fileName+".png"), ...
        Resolution=300);

    savefig(fig, ...
        fullfile(figDir,fileName+".fig"));

end
