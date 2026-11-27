%% STEP 01M - FIRST SCREEN OF A LOCAL TCP TRACKING REGION
% MATLAB R2025b. This is a configuration and voxel screen, not proof that
% a continuous moving target can be tracked. No RL agent is constructed.
clear; clc; close all;

root=fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(root,"src")));
dataDir=fullfile(root,"results","progress1","data");
figDir=fullfile(root,"results","progress1","figures");
assert(isfolder(dataDir) && isfolder(figDir));

%% Provisional assumptions to be reviewed after this screen
sampleCount=8192;
seed=20261120;
jointHalfWidth_rad=0.35;
tcpHalfWidth_m=[0.10 0.10 0.10];
voxelSize_m=0.025;
sigmaMinScreen_m_per_rad=0.10;
conditionScreen=20;
minQualifiedSamplesPerVoxel=3;

ref=load(fullfile(dataDir,"P01_Validated_Reference.mat"), ...
    "qRef","validReference");
tcp=load(fullfile(dataDir,"P01i_Position_Jacobian_Analysis.mat"), ...
    "T_F_TCP");
assert(ref.validReference && numel(ref.qRef)==9);
qRef=ref.qRef(:); qGripper=qRef(8:9); T_F_TCP=tcp.T_F_TCP;
robot=loadrobot("frankaEmikaPanda",DataFormat="column");
lower=zeros(1,7); upper=zeros(1,7);
for j=1:7
    limits=getBody(robot,"panda_link"+j).Joint.PositionLimits;
    lower(j)=limits(1); upper(j)=limits(2);
end
assert(all(qRef(1:7)'>=lower & qRef(1:7)'<=upper));
skipPairs=pandaCollisionSkipPairs(robot);
[referencePairs,referenceCollision]=listSelfCollisionPairs( ...
    robot,qRef,skipPairs);
assert(~referenceCollision && height(referencePairs)==0, ...
    "The stored reference no longer passes the collision check.");
robotTCP=copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp", ...
    "panda_link8",T_F_TCP);
Tref=getTransform(robotTCP,qRef,"panda_tcp");
referencePosition=Tref(1:3,4)';
assert(norm(Tref-forwardKinematicsTCP(robot,qRef(1:7), ...
    T_F_TCP,qGripper),"fro")<1e-8);
Jref=geometricJacobian(robotTCP,qRef,"panda_tcp");
Jvalidated=getTCPJacobian(robot,qRef(1:7),T_F_TCP,qGripper);
assert(norm(Jref(:,1:7)-Jvalidated.JDirect,"fro")<1e-8);

candidateMin=referencePosition-tcpHalfWidth_m;
candidateMax=referencePosition+tcpHalfWidth_m;

%% Reproducible local joint sampling; no clipping or silent limit repair
rng(seed,"twister");
sequence=scramble(sobolset(7),"MatousekAffineOwen");
U=net(sequence,sampleCount);
qSamples=qRef(1:7)'+jointHalfWidth_rad*(2*U-1);
qSamples(1,:)=qRef(1:7)';
withinLimits=all(qSamples>=lower & qSamples<=upper,2);
assert(all(withinLimits), ...
    "Chosen local joint range crossed a joint limit; revise assumptions.");

P=zeros(sampleCount,3);
sigma=zeros(sampleCount,3);
conditionNumber=zeros(sampleCount,1);
for i=1:sampleCount
    qFull=[qSamples(i,:)';qGripper];
    T=getTransform(robotTCP,qFull,"panda_tcp");
    J=geometricJacobian(robotTCP,qFull,"panda_tcp");
    P(i,:)=T(1:3,4)';
    s=svd(J(4:6,1:7),"econ");
    sigma(i,:)=s';
    conditionNumber(i)=s(1)/s(3);
end
assert(norm(P(1,:)-referencePosition)<1e-9);
inside=all(P>=candidateMin & P<=candidateMax,2);
assert(inside(1),"Reference TCP is outside its candidate box.");

%% Every sampled configuration inside the candidate box is collision checked
collisionChecked=false(sampleCount,1);
selfCollision=false(sampleCount,1);
collisionPairCount=zeros(sampleCount,1);
indices=find(inside);
for k=1:numel(indices)
    i=indices(k);
    qFull=[qSamples(i,:)';qGripper];
    [pairs,flag]=listSelfCollisionPairs(robot,qFull,skipPairs);
    collisionChecked(i)=true;
    selfCollision(i)=logical(flag);
    collisionPairCount(i)=height(pairs);
    if mod(k,250)==0
        fprintf("Collision checked %d / %d candidate samples.\n", ...
            k,numel(indices));
    end
end
assert(all(collisionChecked(inside)) && ~selfCollision(1));

dexterityPass=sigma(:,3)>=sigmaMinScreen_m_per_rad & ...
    conditionNumber<=conditionScreen;
qualified=inside & ~selfCollision & dexterityPass;

%% Occupancy and support, with a fixed grid anchored to the candidate box
candidateIndex=floor((P(inside,:)-candidateMin)/voxelSize_m);
[voxelIndex,~,group]=unique(candidateIndex,"rows");
voxelCenters=candidateMin+(voxelIndex+0.5)*voxelSize_m;
nVoxels=size(voxelIndex,1);
insideCount=accumarray(group,1,[nVoxels 1]);
freeInside=~selfCollision(inside);
qualifiedInside=qualified(inside);
freeCount=accumarray(group,double(freeInside),[nVoxels 1]);
qualifiedCount=accumarray(group,double(qualifiedInside),[nVoxels 1]);
medianSigma=accumarray(group,sigma(inside,3),[nVoxels 1],@median);
supported=qualifiedCount>=minQualifiedSamplesPerVoxel;
assert(sum(insideCount)==nnz(inside));
assert(sum(freeCount)==nnz(inside & ~selfCollision));
assert(sum(qualifiedCount)==nnz(qualified));

%% Save every sample, including those outside the candidate box
sampleTable=table((1:sampleCount)',qSamples(:,1),qSamples(:,2), ...
    qSamples(:,3),qSamples(:,4),qSamples(:,5),qSamples(:,6), ...
    qSamples(:,7),P(:,1),P(:,2),P(:,3),sigma(:,3), ...
    conditionNumber,withinLimits,inside,collisionChecked, ...
    selfCollision,collisionPairCount,dexterityPass,qualified, ...
    VariableNames=["SampleIndex","J1_rad","J2_rad","J3_rad", ...
    "J4_rad","J5_rad","J6_rad","J7_rad", ...
    "TCP_X_m","TCP_Y_m","TCP_Z_m","SigmaMin", ...
    "ConditionNumber","WithinLimits","InsideCandidate", ...
    "CollisionChecked","SelfCollision","CollisionPairCount", ...
    "DexterityScreenPass","QualifiedSample"]);
voxelTable=table(voxelIndex(:,1),voxelIndex(:,2),voxelIndex(:,3), ...
    voxelCenters(:,1),voxelCenters(:,2),voxelCenters(:,3), ...
    insideCount,freeCount,qualifiedCount,medianSigma,supported, ...
    VariableNames=["VoxelX","VoxelY","VoxelZ", ...
    "X_m","Y_m","Z_m","InsideSamples","CollisionFreeSamples", ...
    "QualifiedSamples","MedianSigmaMin","Supported"]);
writetable(sampleTable,fullfile(dataDir,"P01M_Local_Region_Samples.csv"));
writetable(voxelTable,fullfile(dataDir,"P01M_Local_Region_Voxels.csv"));
save(fullfile(dataDir,"P01M_Local_Region_Screen.mat"), ...
    "sampleTable","voxelTable","qRef","qGripper","T_F_TCP", ...
    "referencePosition","candidateMin","candidateMax","seed", ...
    "jointHalfWidth_rad","tcpHalfWidth_m","voxelSize_m", ...
    "sigmaMinScreen_m_per_rad","conditionScreen", ...
    "minQualifiedSamplesPerVoxel","skipPairs","-v7.3");

%% Figure 1: show the actual collision and dexterity classifications
fig=figure(Color="white",Position=[100 100 1250 850]);
ax=axes(Parent=fig); hold(ax,"on");
colliding=inside & selfCollision;
lowDex=inside & ~selfCollision & ~dexterityPass;
scatter3(ax,P(qualified,1),P(qualified,2),P(qualified,3), ...
    14,[0.10 0.60 0.27],"filled",DisplayName="Collision-free, dexterity pass");
scatter3(ax,P(lowDex,1),P(lowDex,2),P(lowDex,3), ...
    22,[0.96 0.57 0.12],"filled",DisplayName="Collision-free, low dexterity");
scatter3(ax,P(colliding,1),P(colliding,2),P(colliding,3), ...
    32,[0.80 0.12 0.15],"x",DisplayName="Self-collision");
scatter3(ax,referencePosition(1),referencePosition(2), ...
    referencePosition(3),160,"k","p","filled", ...
    DisplayName="Validated reference");
axis(ax,"equal"); grid(ax,"on"); view(ax,135,25);
xlim(ax,[candidateMin(1) candidateMax(1)]);
ylim(ax,[candidateMin(2) candidateMax(2)]);
zlim(ax,[candidateMin(3) candidateMax(3)]);
xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
title(ax,"Provisional local TCP region: checked configurations");
legend(ax,Location="bestoutside");
hold(ax,"off");
saveFigure(fig,figDir,"P01M_Local_Region_Classification");

%% Figure 2: voxel support in three thin horizontal bands
fig=figure(Color="white",Position=[100 100 1400 600]);
layout=tiledlayout(fig,1,3,TileSpacing="compact",Padding="compact");
heights=referencePosition(3)+[-0.05 0 0.05];
for k=1:3
    ax=nexttile(layout); hold(ax,"on");
    inBand=supported & abs(voxelCenters(:,3)-heights(k))<=voxelSize_m;
    scatter(ax,voxelCenters(inBand,1),voxelCenters(inBand,2), ...
        85,qualifiedCount(inBand),"s","filled");
    plot(ax,referencePosition(1),referencePosition(2), ...
        "kp",MarkerSize=11,MarkerFaceColor="k");
    axis(ax,"equal"); grid(ax,"on");
    xlim(ax,[candidateMin(1) candidateMax(1)]);
    ylim(ax,[candidateMin(2) candidateMax(2)]);
    xlabel(ax,"X (m)"); ylabel(ax,"Y (m)");
    title(ax,sprintf("Z near %.3f m",heights(k)));
    colormap(ax,turbo);
    hold(ax,"off");
end
cb=colorbar(ax); cb.Label.String="Qualified samples per 25 mm voxel";
title(layout,"Provisional local region: sampled voxel support");
saveFigure(fig,figDir,"P01M_Local_Region_Voxel_Support");

%% Concise summary, with limitations stated explicitly
summaryFile=fullfile(dataDir,"P01M_Local_Region_Summary.txt");
fid=fopen(summaryFile,"w"); assert(fid>0);
cleanup=onCleanup(@()fclose(fid));
fprintf(fid,"Step 01M: preliminary local region screen\n");
fprintf(fid,"Reference TCP (m): %s\n",mat2str(referencePosition,8));
fprintf(fid,"Candidate min/max (m): %s / %s\n", ...
    mat2str(candidateMin,8),mat2str(candidateMax,8));
fprintf(fid,"Seed %d; %d scrambled Sobol joint samples, +/- %.3f rad.\n", ...
    seed,sampleCount,jointHalfWidth_rad);
fprintf(fid,"Candidate samples: %d; collision-free: %d; colliding: %d.\n", ...
    nnz(inside),nnz(inside & ~selfCollision),nnz(colliding));
fprintf(fid,"Dexterity pass among collision-free candidate samples: %d.\n", ...
    nnz(qualified));
fprintf(fid,"Screen: sigma_min >= %.3f m/rad and condition <= %.1f.\n", ...
    sigmaMinScreen_m_per_rad,conditionScreen);
fprintf(fid,"Occupied 25 mm voxels: %d; >= %d qualified samples: %d.\n", ...
    nVoxels,minQualifiedSamplesPerVoxel,nnz(supported));
fprintf(fid,"No continuous target-line feasibility or per-step action test yet.\n");
fprintf(fid,"No region is accepted for environment resets by this screen alone.\n");

fprintf("Candidate samples: %d / %d\n",nnz(inside),sampleCount);
fprintf("Collision-free candidate samples: %d\n",nnz(inside & ~selfCollision));
fprintf("Self-colliding candidate samples: %d\n",nnz(colliding));
fprintf("Dexterity-qualified collision-free samples: %d\n",nnz(qualified));
fprintf("Supported 25 mm voxels: %d / %d occupied\n", ...
    nnz(supported),nVoxels);
fprintf("Saved Step 01M screening results and figures.\n");

function saveFigure(fig,folder,stem)
    axesHandles=findall(fig,"Type","axes");
    for n=1:numel(axesHandles)
        try, axesHandles(n).Toolbar.Visible="off"; catch, end
    end
    drawnow;
    exportgraphics(fig,fullfile(folder,stem+".png"),Resolution=300);
    savefig(fig,fullfile(folder,stem+".fig"));
end
