%% STEP 01M.2 - REFERENCE-ANCHORED LOCAL PATH VALIDATION
% MATLAB R2025b. Interpolation is for offline safety screening only.
% It is not the environment action limit or a target-tracking controller.
clear; clc; close all;

root=fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(root,"src")));
dataDir=fullfile(root,"results","progress1","data");
figDir=fullfile(root,"results","progress1","figures");
assert(isfolder(dataDir) && isfolder(figDir));

ref=load(fullfile(dataDir,"P01_Validated_Reference.mat"), ...
    "qRef","validReference");
tcp=load(fullfile(dataDir,"P01i_Position_Jacobian_Analysis.mat"), ...
    "T_F_TCP");
D=readtable(fullfile(dataDir,"P01M_Local_Region_Samples.csv"));
assert(ref.validReference && numel(ref.qRef)==9 && height(D)==8192);
qRef=ref.qRef(:); qGripper=qRef(8:9); T_F_TCP=tcp.T_F_TCP;

% Explicit screening assumptions. Numerical subdivisions are not RL steps.
coreHalfWidth_m=0.05;
outerHalfWidth_m=0.10;
maxInterpolationJointStep_rad=0.02;
sigmaMinScreen_m_per_rad=0.10;
conditionScreen=20;

robot=loadrobot("frankaEmikaPanda",DataFormat="column");
robotTCP=copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp", ...
    "panda_link8",T_F_TCP);
skipPairs=pandaCollisionSkipPairs(robot);
lower=zeros(1,7); upper=zeros(1,7);
for j=1:7
    limits=getBody(robot,"panda_link"+j).Joint.PositionLimits;
    lower(j)=limits(1); upper(j)=limits(2);
end
Tref=getTransform(robotTCP,qRef,"panda_tcp");
referencePosition=Tref(1:3,4)';
assert(norm(Tref-forwardKinematicsTCP(robot,qRef(1:7), ...
    T_F_TCP,qGripper),"fro")<1e-8);
Jref=geometricJacobian(robotTCP,qRef,"panda_tcp");
Jvalidated=getTCPJacobian(robot,qRef(1:7),T_F_TCP,qGripper);
assert(norm(Jref(:,1:7)-Jvalidated.JDirect,"fro")<1e-8);
[refPairs,refCollision]=listSelfCollisionPairs(robot,qRef,skipPairs);
assert(~refCollision && height(refPairs)==0);

names=["TCP_X_m" "TCP_Y_m" "TCP_Z_m"];
Qnames=["J1_rad" "J2_rad" "J3_rad" "J4_rad" ...
    "J5_rad" "J6_rad" "J7_rad"];
P=D{:,names};
Q=D{:,Qnames};
insideCore=all(abs(P-referencePosition)<=coreHalfWidth_m,2);
selected=D(insideCore,:);
assert(~isempty(selected),"No saved configurations fall in the core.");
assert(all(selected.CollisionChecked) && ...
    all(~selected.SelfCollision) && all(selected.QualifiedSample), ...
    "A selected core endpoint did not pass Step 01M screening.");

coreMin=referencePosition-coreHalfWidth_m;
coreMax=referencePosition+coreHalfWidth_m;
outerMin=referencePosition-outerHalfWidth_m;
outerMax=referencePosition+outerHalfWidth_m;
nPaths=height(selected);
summaryRows=cell(nPaths,1);
stepRows=cell(nPaths,1);

for route=1:nPaths
    qEnd=selected{route,Qnames};
    targetPosition=selected{route,names};
    maxDelta=max(abs(qEnd-qRef(1:7)'));
    nSegments=max(1,ceil(maxDelta/maxInterpolationJointStep_rad));
    tau=linspace(0,1,nSegments+1)';
    qPath=qRef(1:7)'+tau.*(qEnd-qRef(1:7)');
    nSteps=numel(tau);
    positions=zeros(nSteps,3);
    sigmaMin=zeros(nSteps,1);
    conditionNumber=zeros(nSteps,1);
    withinLimits=false(nSteps,1);
    collision=false(nSteps,1);

    for k=1:nSteps
        qArm=qPath(k,:);
        qFull=[qArm';qGripper];
        withinLimits(k)=all(qArm>=lower-1e-10 & qArm<=upper+1e-10);
        [~,collision(k)]=listSelfCollisionPairs(robot,qFull,skipPairs);
        T=getTransform(robotTCP,qFull,"panda_tcp");
        J=geometricJacobian(robotTCP,qFull,"panda_tcp");
        s=svd(J(4:6,1:7),"econ");
        positions(k,:)=T(1:3,4)';
        sigmaMin(k)=s(3);
        conditionNumber(k)=s(1)/s(3);
    end

    assert(norm(positions(1,:)-referencePosition)<1e-9);
    assert(norm(positions(end,:)-targetPosition)<1e-8, ...
        "Saved endpoint does not match current TCP model.");
    insideOuter=all(positions>=outerMin-1e-10 & ...
        positions<=outerMax+1e-10,2);
    insideInner=all(positions>=coreMin-1e-10 & ...
        positions<=coreMax+1e-10,2);
    dexterityPass=sigmaMin>=sigmaMinScreen_m_per_rad & ...
        conditionNumber<=conditionScreen;
    chord=referencePosition+tau.*(targetPosition-referencePosition);
    chordError=vecnorm(positions-chord,2,2);
    failure=~withinLimits | collision | ~insideOuter | ~dexterityPass;
    firstFailure=find(failure,1,"first");
    if isempty(firstFailure), firstFailure=NaN; end
    pathPass=~any(failure);
    actualMaxStep=max(abs(diff(qPath,1,1)),[],"all");
    assert(actualMaxStep<=maxInterpolationJointStep_rad+1e-12);

    summaryRows{route}=table(selected.SampleIndex(route),nSegments, ...
        actualMaxStep,all(withinLimits),any(collision), ...
        all(insideOuter),all(insideInner),all(dexterityPass), ...
        min(sigmaMin),max(conditionNumber),max(chordError), ...
        max(vecnorm(positions-referencePosition,2,2)), ...
        firstFailure,pathPass,VariableNames=[ ...
        "SampleIndex","Segments","MaxJointSubdivision_rad", ...
        "AllWithinLimits","AnySelfCollision","AllInsideOuterBox", ...
        "AllInsideCore","AllDexterityPass","MinSigmaAlongPath", ...
        "MaxConditionAlongPath","MaxTCPChordDeviation_m", ...
        "MaxTCPDistanceFromReference_m","FirstFailureStep","PathPass"]);
    stepRows{route}=table(repmat(selected.SampleIndex(route),nSteps,1), ...
        (0:nSegments)',tau,positions(:,1),positions(:,2),positions(:,3), ...
        withinLimits,collision,insideOuter,insideInner, ...
        sigmaMin,conditionNumber,dexterityPass,chordError, ...
        VariableNames=["SampleIndex","SubdivisionIndex","Fraction", ...
        "TCP_X_m","TCP_Y_m","TCP_Z_m","WithinLimits", ...
        "SelfCollision","InsideOuterBox","InsideCore", ...
        "SigmaMin","ConditionNumber","DexterityPass", ...
        "TCPChordDeviation_m"]);
    if mod(route,25)==0 || route==nPaths
        fprintf("Validated %d / %d reference paths.\n",route,nPaths);
    end
end

pathTable=vertcat(summaryRows{:});
pathStepTable=vertcat(stepRows{:});
writetable(pathTable,fullfile(dataDir,"P01M2_Reference_Paths.csv"));
writetable(pathStepTable,fullfile(dataDir,"P01M2_Reference_Path_Steps.csv"));
save(fullfile(dataDir,"P01M2_Reference_Path_Validation.mat"), ...
    "pathTable","pathStepTable","referencePosition", ...
    "coreHalfWidth_m","outerHalfWidth_m", ...
    "maxInterpolationJointStep_rad", ...
    "sigmaMinScreen_m_per_rad","conditionScreen", ...
    "qRef","qGripper","T_F_TCP","skipPairs","-v7.3");

%% Figure 1: tested endpoints, with failure status
fig=figure(Color="white",Position=[100 100 1200 800]);
ax=axes(Parent=fig); hold(ax,"on");
endpoints=selected{:,names};
pass=pathTable.PathPass;
scatter3(ax,endpoints(pass,1),endpoints(pass,2), ...
    endpoints(pass,3),28,[0.10 0.60 0.27],"filled", ...
    DisplayName="Reference path passes");
scatter3(ax,endpoints(~pass,1),endpoints(~pass,2), ...
    endpoints(~pass,3),50,[0.80 0.12 0.15],"x", ...
    DisplayName="Reference path fails");
scatter3(ax,referencePosition(1),referencePosition(2), ...
    referencePosition(3),160,"k","p","filled", ...
    DisplayName="Validated reference");
axis(ax,"equal"); grid(ax,"on"); view(ax,135,25);
xlim(ax,[outerMin(1) outerMax(1)]);
ylim(ax,[outerMin(2) outerMax(2)]);
zlim(ax,[outerMin(3) outerMax(3)]);
xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
title(ax,"Reference-anchored joint-path validation in the local core");
legend(ax,Location="bestoutside"); hold(ax,"off");
saveFigure(fig,figDir,"P01M2_Reference_Path_Endpoints");

%% Figure 2: path curvature versus endpoint distance
fig=figure(Color="white",Position=[100 100 1100 750]);
ax=axes(Parent=fig); hold(ax,"on");
distance=vecnorm(endpoints-referencePosition,2,2)*1000;
deviation=pathTable.MaxTCPChordDeviation_m*1000;
scatter(ax,distance(pass),deviation(pass),35, ...
    pathTable.MinSigmaAlongPath(pass),"filled");
if any(~pass)
    scatter(ax,distance(~pass),deviation(~pass),55,"r","x");
end
grid(ax,"on"); colormap(ax,turbo);
cb=colorbar(ax); cb.Label.String="Minimum sigma along path (m/rad)";
xlabel(ax,"Endpoint TCP distance from reference (mm)");
ylabel(ax,"Maximum deviation from straight TCP chord (mm)");
title(ax,"Joint interpolation geometry (not a tracking trajectory)");
hold(ax,"off");
saveFigure(fig,figDir,"P01M2_TCP_Path_Chord_Deviation");

fid=fopen(fullfile(dataDir,"P01M2_Reference_Path_Summary.txt"),"w");
assert(fid>0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,"Step 01M.2: reference-anchored local joint-path screen\n");
fprintf(fid,"Core: reference TCP +/- %.3f m; outer box +/- %.3f m.\n", ...
    coreHalfWidth_m,outerHalfWidth_m);
fprintf(fid,"Numerical maximum joint subdivision: %.3f rad.\n", ...
    maxInterpolationJointStep_rad);
fprintf(fid,"Tested endpoints: %d; passing paths: %d; failing paths: %d.\n", ...
    nPaths,nnz(pass),nnz(~pass));
fprintf(fid,"Paths with collision: %d; outside outer box: %d; low dexterity: %d.\n", ...
    nnz(pathTable.AnySelfCollision), ...
    nnz(~pathTable.AllInsideOuterBox), ...
    nnz(~pathTable.AllDexterityPass));
fprintf(fid,"Paths staying inside core: %d.\n",nnz(pathTable.AllInsideCore));
fprintf(fid,"Maximum TCP chord deviation: %.6f m.\n",max(deviation)/1000);
fprintf(fid,"Minimum sigma along any path: %.6f m/rad.\n", ...
    min(pathTable.MinSigmaAlongPath));
fprintf(fid,"Maximum condition along any path: %.6f.\n", ...
    max(pathTable.MaxConditionAlongPath));
fprintf(fid,"These are sampled joint-interpolation paths, not straight TCP tracking.\n");
fprintf(fid,"No complete region or moving-target success claim follows from this test.\n");

fprintf("Tested %d paths; %d passed, %d failed.\n", ...
    nPaths,nnz(pass),nnz(~pass));
fprintf("Paths with collision: %d; outside outer box: %d.\n", ...
    nnz(pathTable.AnySelfCollision),nnz(~pathTable.AllInsideOuterBox));
fprintf("Paths staying inside core: %d.\n",nnz(pathTable.AllInsideCore));
fprintf("Maximum TCP chord deviation: %.2f mm.\n",max(deviation));
fprintf("Saved Step 01M.2 data and figures.\n");

function saveFigure(fig,folder,stem)
    axesHandles=findall(fig,"Type","axes");
    for n=1:numel(axesHandles)
        try, axesHandles(n).Toolbar.Visible="off"; catch, end
    end
    drawnow;
    exportgraphics(fig,fullfile(folder,stem+".png"),Resolution=300);
    savefig(fig,fullfile(folder,stem+".fig"));
end
