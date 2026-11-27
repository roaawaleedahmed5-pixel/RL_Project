%% STEP 01L.1 - VISUALIZE THE EXTENDED SAMPLED TCP WORKSPACE
% MATLAB R2025b. Uses the completed Sobol scramble 1 checkpoint only.
% No robot kinematics, collision checks, or new sampling are performed.
clear; clc; close all;

root = fileparts(fileparts(mfilename("fullpath")));
dataDir = fullfile(root,"results","progress1","data");
figDir = fullfile(root,"results","progress1","figures");
inputFile = fullfile(dataDir,"P01L1_Method_2.mat");
analysisFile = fullfile(dataDir,"P01L1_Analysis.mat");
assert(isfile(inputFile) && isfile(analysisFile), ...
    "Completed Step 01L.1 data is required.");
assert(isfolder(figDir),"The existing progress1 figures folder is missing.");

D = load(inputFile,"position","sigma","completedN","seed","methodName");
A = load(analysisFile,"gridOrigin","sampleSizes","T_F_TCP");
assert(D.completedN==131072 && size(D.position,1)==131072 ...
    && size(D.sigma,1)==131072);
assert(D.methodName=="Scrambled Sobol 1" && D.seed==20261117);
assert(all(isfinite(D.position),"all") && all(isfinite(D.sigma),"all"));
assert(numel(A.gridOrigin)==3 && A.sampleSizes(end)==D.completedN);

P = D.position;
sigmaMin = D.sigma(:,3);
origin = A.gridOrigin;
h = 0.05; % 50 mm, matching the Step 01K visualization resolution.
sampleSizes = [16384 131072];
referencePosition = P(1,:);
colorLimits = [0 max(sigmaMin)];

%% Same grid and camera for the old and extended sample counts.
maps = cell(2,1);
for k=1:2
    N=sampleSizes(k);
    index=floor((P(1:N,:)-origin)/h);
    [uniqueIndex,~,group]=unique(index,"rows");
    counts=accumarray(group,1);
    medianSigma=accumarray(group,sigmaMin(1:N),[],@median);
    centers=origin+(uniqueIndex+0.5)*h;
    maps{k}=struct("centers",centers,"counts",counts, ...
        "medianSigma",medianSigma,"indices",uniqueIndex);
    assert(sum(counts)==N);
end

fig=figure(Color="white",Position=[100 100 1500 730]);
layout=tiledlayout(fig,1,2,TileSpacing="compact",Padding="compact");
for k=1:2
    ax=nexttile(layout); hold(ax,"on");
    M=maps{k}; C=M.centers;
    scatter3(ax,C(:,1),C(:,2),C(:,3),7,M.medianSigma,"filled");
    scatter3(ax,referencePosition(1),referencePosition(2), ...
        referencePosition(3),125,"k","p","filled");
    hold(ax,"off");
    axis(ax,"equal"); grid(ax,"on"); view(ax,135,25);
    xlim(ax,[-1 1]); ylim(ax,[-1 1]); zlim(ax,[-0.5 1.4]);
    colormap(ax,turbo); clim(ax,colorLimits);
    xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
    title(ax,sprintf("%s | %d samples | %d occupied 50 mm voxels", ...
        string(D.methodName),sampleSizes(k),size(C,1)));
end
cb=colorbar(ax); cb.Label.String="Median minimum singular value (m/rad)";
title(layout,"Sampled Panda TCP workspace: initial versus extended set");
saveWorkspaceFigure(fig,figDir,"P01L1_Extended_TCP_Workspace_3D");

%% Horizontal XY maps show the interior at five heights.
sliceHeights=[0.2 0.4 0.6 0.8 1.0];
halfThickness=0.05;
ix=floor((P(:,1)-origin(1))/h);
iy=floor((P(:,2)-origin(2))/h);
minIx=min(ix); maxIx=max(ix); minIy=min(iy); maxIy=max(iy);
nx=maxIx-minIx+1; ny=maxIy-minIy+1;
xCenters=origin(1)+((minIx:maxIx)+0.5)*h;
yCenters=origin(2)+((minIy:maxIy)+0.5)*h;
sliceSamples=zeros(numel(sliceHeights),1);
occupiedXYCells=zeros(numel(sliceHeights),1);

fig=figure(Color="white",Position=[100 100 1450 950]);
layout=tiledlayout(fig,2,3,TileSpacing="compact",Padding="compact");
for k=1:numel(sliceHeights)
    inSlice=abs(P(:,3)-sliceHeights(k))<=halfThickness;
    sliceSamples(k)=nnz(inSlice);
    flat=sub2ind([nx ny],ix(inSlice)-minIx+1,iy(inSlice)-minIy+1);
    values=accumarray(flat,sigmaMin(inSlice),[nx*ny 1],@median,NaN);
    heat=reshape(values,[nx ny])';
    occupiedXYCells(k)=nnz(isfinite(heat));
    ax=nexttile(layout);
    img=imagesc(ax,xCenters,yCenters,heat);
    img.AlphaData=double(isfinite(heat));
    ax.Color="white"; ax.YDir="normal";
    axis(ax,"image"); grid(ax,"on");
    xlim(ax,[-1 1]); ylim(ax,[-1 1]);
    colormap(ax,turbo); clim(ax,colorLimits);
    xlabel(ax,"X (m)"); ylabel(ax,"Y (m)");
    title(ax,sprintf("Z = %.1f +/- %.2f m | %d samples", ...
        sliceHeights(k),halfThickness,sliceSamples(k)));
    dataAx=ax;
end
ax=nexttile(layout); axis(ax,"off");
text(ax,0.05,0.85,"Interpretation",Units="normalized", ...
    FontWeight="bold",FontSize=13);
text(ax,0.05,0.67,"Colored: sampled TCP positions",Units="normalized");
text(ax,0.05,0.52,"White: no samples observed",Units="normalized");
text(ax,0.05,0.37,"Color: median position dexterity",Units="normalized");
text(ax,0.05,0.22,"Collision status: unknown",Units="normalized");
cb=colorbar(dataAx); cb.Label.String="Median minimum singular value (m/rad)";
title(layout,"Extended Panda TCP workspace: horizontal slices");
saveWorkspaceFigure(fig,figDir,"P01L1_Extended_TCP_Workspace_Slices");

%% Preserve the voxel map and concise slice counts for report tables.
M=maps{2}; C=M.centers;
voxelTable=table(C(:,1),C(:,2),C(:,3),M.counts,M.medianSigma, ...
    VariableNames=["X_m","Y_m","Z_m","SampleCount", ...
    "MedianSigmaMin"]);
sliceTable=table(sliceHeights(:),sliceSamples,occupiedXYCells, ...
    VariableNames=["SliceHeight_m","SampleCount","OccupiedXYCells"]);
writetable(voxelTable,fullfile(dataDir,"P01L1_50mm_Voxel_Workspace.csv"));
writetable(sliceTable,fullfile(dataDir,"P01L1_Workspace_Slices.csv"));
save(fullfile(dataDir,"P01L1_Workspace_Visualization.mat"), ...
    "h","origin","sampleSizes","sliceHeights","halfThickness", ...
    "voxelTable","sliceTable","referencePosition");

fprintf("Step 01L.1 sampled TCP workspace visualization completed.\n");
fprintf("16,384 samples: %d occupied 50 mm voxels.\n", ...
    size(maps{1}.centers,1));
fprintf("131,072 samples: %d occupied 50 mm voxels.\n", ...
    size(maps{2}.centers,1));
disp(sliceTable);
fprintf("Figures saved in %s\n",figDir);
fprintf("These maps do not establish collision-free reachability.\n");

function saveWorkspaceFigure(fig,folder,stem)
    axesHandles=findall(fig,"Type","axes");
    for n=1:numel(axesHandles)
        try, axesHandles(n).Toolbar.Visible="off"; catch, end
    end
    drawnow;
    exportgraphics(fig,fullfile(folder,stem+".png"),Resolution=300);
    savefig(fig,fullfile(folder,stem+".fig"));
end
