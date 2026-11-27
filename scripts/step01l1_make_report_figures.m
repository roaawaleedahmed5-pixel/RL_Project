%% STEP 01L.1 - REPORT FIGURES FROM SAVED RESULTS
% Reads the completed convergence CSV. No robot model or sampling is run.
clear; clc; close all;

root = fileparts(fileparts(mfilename("fullpath")));
dataDir = fullfile(root,"results","progress1","data");
figureDir = fullfile(root,"results","progress1","figures");
source = fullfile(dataDir,"P01L1_Convergence.csv");
assert(isfile(source),"Run Step 01L.1 before generating report figures.");
if ~isfolder(figureDir), mkdir(figureDir); end
S = readtable(source);
sampleSizes = [16384 32768 65536 131072];
methodNames = ["Uniform random" "Sobol scramble 1" ...
    "Sobol scramble 2" "Sobol scramble 3"];
colors = lines(4);
axisNames = ["X" "Y" "Z"];
voxelMM = [25 50 100];
assert(height(S)==16 && all(ismember(sampleSizes,S.N)), ...
    "The Step 01L.1 convergence table is incomplete.");

%% Boundary movement in each Cartesian direction
fig = figure(Color="white",Position=[100 100 1200 950]);
t = tiledlayout(fig,3,1,TileSpacing="compact",Padding="compact");
for a=1:3
    ax=nexttile(t); hold(ax,"on");
    for m=1:4
        R=sortrows(S(S.MethodID==m,:),"N");
        plot(ax,R.N,R.("Min"+axisNames(a)),"-o",Color=colors(m,:), ...
            LineWidth=1.3,DisplayName=methodNames(m));
        plot(ax,R.N,R.("Max"+axisNames(a)),"--o", ...
            Color=colors(m,:),LineWidth=1.3,HandleVisibility="off");
    end
    grid(ax,"on"); xlim(ax,[sampleSizes(1) sampleSizes(end)]);
    xticks(ax,sampleSizes); xlabel(ax,"Joint-space samples");
    ylabel(ax,axisNames(a)+" boundary (m)");
    title(ax,axisNames(a)+": solid = minimum, dashed = maximum");
    if a==1, legend(ax,Location="eastoutside"); end
end
title(t,"Observed TCP workspace boundaries");
saveReportFigure(fig,figureDir,"P01L1_Report_Boundaries");

%% Newly discovered voxels per doubling, relative to previous occupancy
fig = figure(Color="white",Position=[100 100 1200 900]);
t = tiledlayout(fig,3,1,TileSpacing="compact",Padding="compact");
for v=1:3
    ax=nexttile(t); hold(ax,"on");
    for m=1:4
        R=sortrows(S(S.MethodID==m,:),"N");
        occupied=R.("OccupiedVoxels_"+v);
        new=R.("NewVoxels_"+v);
        fraction=100*new(2:end)./occupied(1:end-1);
        plot(ax,R.N(2:end),fraction,"-o",Color=colors(m,:), ...
            LineWidth=1.5,DisplayName=methodNames(m));
    end
    grid(ax,"on"); xticks(ax,sampleSizes(2:end));
    xlim(ax,[sampleSizes(2) sampleSizes(end)]);
    xlabel(ax,"Total joint-space samples");
    ylabel(ax,"New voxels / prior count (%)");
    title(ax,sprintf("%d mm grid",voxelMM(v)));
    if v==1, legend(ax,Location="eastoutside"); end
end
title(t,"Voxel discovery remains substantial");
saveReportFigure(fig,figureDir,"P01L1_Report_Voxel_Discovery");

%% New voxels per additional joint-space sample
fig = figure(Color="white",Position=[100 100 1200 900]);
t = tiledlayout(fig,3,1,TileSpacing="compact",Padding="compact");
for v=1:3
    ax=nexttile(t); hold(ax,"on");
    for m=1:4
        R=sortrows(S(S.MethodID==m,:),"N");
        rate=R.("DiscoveryRate_"+v);
        plot(ax,R.N(2:end),rate(2:end), ...
            "-o",Color=colors(m,:),LineWidth=1.5, ...
            DisplayName=methodNames(m));
    end
    grid(ax,"on"); xticks(ax,sampleSizes(2:end));
    xlim(ax,[sampleSizes(2) sampleSizes(end)]);
    xlabel(ax,"Total joint-space samples");
    ylabel(ax,"New voxels / sample");
    title(ax,sprintf("%d mm grid",voxelMM(v)));
    if v==1, legend(ax,Location="eastoutside"); end
end
title(t,"Voxel discovery rate by resolution");
saveReportFigure(fig,figureDir,"P01L1_Report_Discovery_Rate");

%% Median dexterity statistics
fig = figure(Color="white",Position=[100 100 1200 750]);
t = tiledlayout(fig,2,1,TileSpacing="compact",Padding="compact");
variables=["SigmaMinMedian" "ManipMedian"];
ylabels=["Median minimum singular value (m/rad)" ...
         "Median position manipulability"];
for k=1:2
    ax=nexttile(t); hold(ax,"on");
    for m=1:4
        R=sortrows(S(S.MethodID==m,:),"N");
        plot(ax,R.N,R.(variables(k)),"-o",Color=colors(m,:), ...
            LineWidth=1.5,DisplayName=methodNames(m));
    end
    grid(ax,"on"); xticks(ax,sampleSizes);
    xlim(ax,[sampleSizes(1) sampleSizes(end)]);
    xlabel(ax,"Joint-space samples"); ylabel(ax,ylabels(k));
    if k==1, legend(ax,Location="eastoutside"); end
end
title(t,"TCP position dexterity distribution medians");
saveReportFigure(fig,figureDir,"P01L1_Report_Dexterity");

fprintf("Saved four report figures (PNG and FIG) in:\n%s\n",figureDir);

function saveReportFigure(fig,folder,stem)
    exportgraphics(fig,fullfile(folder,stem+".png"),Resolution=300);
    savefig(fig,fullfile(folder,stem+".fig"));
    close(fig);
end
