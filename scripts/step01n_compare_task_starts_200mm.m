%% STEP 01N - COMPARE qRef AND qReady FOR A 200 mm MOVING-TARGET LINE
% MATLAB R2025b. Uses the validated fingertip-center TCP and fixed 0.02 m
% finger positions. This is an offline start/target-geometry screen. It does
% not construct an IK path, controller, RL environment, or tracking result.
clear; clc; close all;

root=fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(root,"src")));
dataDir=fullfile(root,"results","progress1","data");
figDir=fullfile(root,"results","progress1","figures");
assert(isfolder(dataDir) && isfolder(figDir));

%% Fixed TA settings and documented project choices
dt_s=0.05;
maxSteps=400;
maxIncrement_rad=0.01;
targetSpeed_mps=0.01;
lineLength_m=targetSpeed_mps*dt_s*maxSteps;
workspaceBox_m=[0.30 0.65; -0.30 0.30; 0.15 0.60];
fingerPosition_m=0.02; % Each finger joint; fixed throughout the project.
sigmaMinScreen_m_per_rad=0.10;
conditionScreen=20;
assert(abs(lineLength_m-0.20)<1e-12);

ref=load(fullfile(dataDir,"P01_Validated_Reference.mat"), ...
    "qRef","validReference");
tcp=load(fullfile(dataDir,"P01i_Position_Jacobian_Analysis.mat"), ...
    "T_F_TCP");
assert(ref.validReference && numel(ref.qRef)==9);
qRefArm=ref.qRef(1:7)';
qReadyArm=[0 -0.785 0 -2.356 0 1.571 0.785];
startNames=["Validated qRef";"TA nominal qReady"];
Qarm=[qRefArm;qReadyArm];
nStarts=size(Qarm,1);
qFingers=fingerPosition_m*ones(2,1);
T_F_TCP=tcp.T_F_TCP;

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

% Reproducible validation directions: all nonzero signed axis/diagonal
% vectors from {-1,0,1}^3, normalized to unit length.
directions=zeros(26,3); directionLabels=strings(26,1); n=0;
for dx=-1:1
    for dy=-1:1
        for dz=-1:1
            raw=[dx dy dz];
            if all(raw==0), continue; end
            n=n+1;
            directions(n,:)=raw/norm(raw);
            directionLabels(n)=sprintf("[%+d %+d %+d]",dx,dy,dz);
        end
    end
end
assert(n==26 && all(abs(vecnorm(directions,2,2)-1)<1e-12));

time_s=(0:maxSteps)'*dt_s;
nTime=numel(time_s);
assert(abs(time_s(end)-20)<1e-12 && nTime==401);

startRows=cell(nStarts,1);
lineRows=cell(nStarts*26,1);
stepRows=cell(nStarts*26,1);
row=0;

for sIdx=1:nStarts
    qArm=Qarm(sIdx,:);
    qFull=[qArm';qFingers];
    withinJointLimits=all(qArm>=lower-1e-12 & qArm<=upper+1e-12);
    [collisionPairs,selfCollision]=listSelfCollisionPairs( ...
        robot,qFull,skipPairs);
    T=getTransform(robotTCP,qFull,"panda_tcp");
    tcpPosition=T(1:3,4)';
    J=geometricJacobian(robotTCP,qFull,"panda_tcp");
    Jposition=J(4:6,1:7);
    singularValues=svd(Jposition,"econ");
    sigmaMin=singularValues(3);
    conditionNumber=singularValues(1)/singularValues(3);
    dexterityPass=sigmaMin>=sigmaMinScreen_m_per_rad && ...
        conditionNumber<=conditionScreen;
    startInsideBox=all(tcpPosition>=workspaceBox_m(:,1)'-1e-12 & ...
        tcpPosition<=workspaceBox_m(:,2)'+1e-12);
    startValid=withinJointLimits && ~selfCollision && ...
        dexterityPass && startInsideBox;

    geometricCount=0; localActionCount=0; supportedCount=0;
    collisionText="None";
    if selfCollision
        collisionText=strjoin(collisionPairs.BodyA+" <-> "+ ...
            collisionPairs.BodyB,"; ");
    end

    for dIdx=1:26
        row=row+1;
        direction=directions(dIdx,:);
        targetVelocity=targetSpeed_mps*direction;
        targetPositions=tcpPosition+time_s.*targetVelocity;
        insideBox=all(targetPositions>=workspaceBox_m(:,1)'-1e-12 & ...
            targetPositions<=workspaceBox_m(:,2)'+1e-12,2);
        entireLineInsideBox=all(insideBox);
        faceClearances=[targetPositions-workspaceBox_m(:,1)', ...
            workspaceBox_m(:,2)'-targetPositions];
        minimumBoxClearance=min(faceClearances,[],"all");

        % Minimum-2-norm joint increment predicted by the position Jacobian
        % for only the first 0.5 mm target displacement. Orientation is free.
        desiredTCPIncrement=(targetVelocity*dt_s)';
        localJointIncrement=pinv(Jposition)*desiredTCPIncrement;
        maxLocalJointIncrement=max(abs(localJointIncrement));
        localActionPass=maxLocalJointIncrement<=maxIncrement_rad+1e-12;
        geometryPass=startValid && entireLineInsideBox;
        locallySupported=geometryPass && localActionPass;
        geometricCount=geometricCount+geometryPass;
        localActionCount=localActionCount+localActionPass;
        supportedCount=supportedCount+locallySupported;

        lineRows{row}=table(sIdx,startNames(sIdx),dIdx, ...
            directionLabels(dIdx),direction(1),direction(2),direction(3), ...
            tcpPosition(1),tcpPosition(2),tcpPosition(3), ...
            targetPositions(end,1),targetPositions(end,2), ...
            targetPositions(end,3),lineLength_m,targetSpeed_mps, ...
            entireLineInsideBox,minimumBoxClearance, ...
            maxLocalJointIncrement,localActionPass,geometryPass, ...
            locallySupported,VariableNames=["StartID","StartName", ...
            "DirectionID","DirectionLabel","DirectionX","DirectionY", ...
            "DirectionZ","TargetStartX_m","TargetStartY_m", ...
            "TargetStartZ_m","TargetEndX_m","TargetEndY_m", ...
            "TargetEndZ_m","LineLength_m","TargetSpeed_mps", ...
            "EntireLineInsideBox","MinimumBoxClearance_m", ...
            "InitialMaxJointIncrementEstimate_rad", ...
            "InitialActionLimitPass","GeometryPass", ...
            "LocallySupported"]);
        stepRows{row}=table(repmat(sIdx,nTime,1), ...
            repmat(dIdx,nTime,1),(0:maxSteps)',time_s, ...
            targetPositions(:,1),targetPositions(:,2), ...
            targetPositions(:,3),insideBox,VariableNames=["StartID", ...
            "DirectionID","StepIndex","Time_s","TargetX_m", ...
            "TargetY_m","TargetZ_m","InsideWorkspaceBox"]);
    end

    startRows{sIdx}=table(sIdx,startNames(sIdx), ...
        qArm(1),qArm(2),qArm(3),qArm(4),qArm(5),qArm(6),qArm(7), ...
        fingerPosition_m,tcpPosition(1),tcpPosition(2),tcpPosition(3), ...
        withinJointLimits,selfCollision,collisionText,startInsideBox, ...
        sigmaMin,conditionNumber,dexterityPass,startValid, ...
        geometricCount,localActionCount,supportedCount, ...
        VariableNames=["StartID","StartName","J1_rad","J2_rad", ...
        "J3_rad","J4_rad","J5_rad","J6_rad","J7_rad", ...
        "FingerPositionEach_m","TCP_X_m","TCP_Y_m","TCP_Z_m", ...
        "WithinJointLimits","SelfCollision","CollisionPairs", ...
        "TCPInsideWorkspaceBox","SigmaMin_m_per_rad", ...
        "ConditionNumber","DexterityPass","StartValid", ...
        "Geometric200mmDirections","InitialActionPassDirections", ...
        "LocallySupported200mmDirections"]);
end

startTable=vertcat(startRows{:});
lineTable=vertcat(lineRows{:});
targetStepTable=vertcat(stepRows{:});
assert(height(startTable)==2 && height(lineTable)==52 && ...
    height(targetStepTable)==52*401);

% Rank valid candidates by the number of 200 mm directions supported by
% workspace geometry and the initial local action check.
score=startTable.LocallySupported200mmDirections;
score(~startTable.StartValid)=-1;
[bestScore,bestIndex]=max(score);
if bestScore<1
    recommendedStart="None: neither candidate supports a screened line";
else
    recommendedStart=startTable.StartName(bestIndex);
end

writetable(startTable,fullfile(dataDir, ...
    "P01N_Start_Configuration_Comparison.csv"));
writetable(lineTable,fullfile(dataDir, ...
    "P01N_200mm_Target_Line_Candidates.csv"));
writetable(targetStepTable,fullfile(dataDir, ...
    "P01N_200mm_Target_Line_Steps.csv"));
save(fullfile(dataDir,"P01N_Start_And_Line_Screen.mat"), ...
    "startTable","lineTable","targetStepTable","recommendedStart", ...
    "directions","directionLabels","workspaceBox_m","dt_s", ...
    "maxSteps","maxIncrement_rad","targetSpeed_mps","lineLength_m", ...
    "fingerPosition_m","T_F_TCP","qRefArm","qReadyArm","-v7.3");

%% Figure: one panel per start candidate
fig=figure(Color="white",Position=[80 80 1500 720]);
layout=tiledlayout(fig,1,2,TileSpacing="compact",Padding="compact");
colors=[0.10 0.48 0.78;0.55 0.25 0.70];
for sIdx=1:nStarts
    ax=nexttile(layout); hold(ax,"on");
    drawBox(ax,workspaceBox_m);
    rows=lineTable.StartID==sIdx;
    lines=lineTable(rows,:);
    for k=1:height(lines)
        P=[lines.TargetStartX_m(k),lines.TargetStartY_m(k), ...
            lines.TargetStartZ_m(k);lines.TargetEndX_m(k), ...
            lines.TargetEndY_m(k),lines.TargetEndZ_m(k)];
        if lines.LocallySupported(k)
            plot3(ax,P(:,1),P(:,2),P(:,3),Color=colors(sIdx,:), ...
                LineWidth=2,HandleVisibility="off");
        else
            plot3(ax,P(:,1),P(:,2),P(:,3),"--", ...
                Color=[0.78 0.78 0.78],LineWidth=0.8, ...
                HandleVisibility="off");
        end
    end
    scatter3(ax,startTable.TCP_X_m(sIdx),startTable.TCP_Y_m(sIdx), ...
        startTable.TCP_Z_m(sIdx),130,colors(sIdx,:),"p","filled");
    axis(ax,"equal"); grid(ax,"on"); view(ax,132,24);
    xlim(ax,workspaceBox_m(1,:)); ylim(ax,workspaceBox_m(2,:));
    zlim(ax,workspaceBox_m(3,:));
    xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
    title(ax,sprintf("%s: %d/26 supported directions", ...
        startNames(sIdx),startTable.LocallySupported200mmDirections(sIdx)));
    hold(ax,"off");
end
title(layout,"200 mm target-line screen: TCP start equals target start");
saveFigure(fig,figDir,"P01N_200mm_Start_Comparison");

fid=fopen(fullfile(dataDir,"P01N_Start_And_Line_Summary.txt"),"w");
assert(fid>0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,"Step 01N: qRef versus qReady for a 200 mm target line\n");
fprintf(fid,"Measurement frame: validated fingertip-center TCP.\n");
fprintf(fid,"Fixed finger position: %.3f m per finger joint.\n", ...
    fingerPosition_m);
fprintf(fid,"TA settings: dt %.3f s; 400 steps; duration %.1f s; max increment %.3f rad.\n", ...
    dt_s,dt_s*maxSteps,maxIncrement_rad);
fprintf(fid,"Target: starts at robot TCP; speed %.3f m/s; line length %.3f m.\n", ...
    targetSpeed_mps,lineLength_m);
fprintf(fid,"Workspace box: X [%.2f %.2f], Y [%.2f %.2f], Z [%.2f %.2f] m.\n", ...
    workspaceBox_m(1,:),workspaceBox_m(2,:),workspaceBox_m(3,:));
for sIdx=1:nStarts
    fprintf(fid,"\n%s\n",startTable.StartName(sIdx));
    fprintf(fid,"  q arm (rad): [%.4f %.4f %.4f %.4f %.4f %.4f %.4f]\n", ...
        Qarm(sIdx,:));
    fprintf(fid,"  TCP (m): [%.8f %.8f %.8f]\n", ...
        startTable{sIdx,["TCP_X_m" "TCP_Y_m" "TCP_Z_m"]});
    fprintf(fid,"  limits %d; collision %d; inside box %d; dexterity %d; valid %d.\n", ...
        startTable.WithinJointLimits(sIdx),startTable.SelfCollision(sIdx), ...
        startTable.TCPInsideWorkspaceBox(sIdx), ...
        startTable.DexterityPass(sIdx),startTable.StartValid(sIdx));
    fprintf(fid,"  sigma min %.6f m/rad; condition %.6f.\n", ...
        startTable.SigmaMin_m_per_rad(sIdx), ...
        startTable.ConditionNumber(sIdx));
    fprintf(fid,"  200 mm lines inside box: %d / 26.\n", ...
        startTable.Geometric200mmDirections(sIdx));
    fprintf(fid,"  lines also passing initial local action estimate: %d / 26.\n", ...
        startTable.LocallySupported200mmDirections(sIdx));
    fprintf(fid,"  collision pairs: %s\n",startTable.CollisionPairs(sIdx));
end
fprintf(fid,"\nScreen recommendation: %s.\n",recommendedStart);
fprintf(fid,"The action calculation is a first-step minimum-norm Jacobian estimate only.\n");
fprintf(fid,"Full-line robot feasibility and moving-target tracking remain untested.\n");

fprintf("Step 01N start and 200 mm target-line screen complete.\n");
for sIdx=1:nStarts
    fprintf("%s: valid=%d, 200 mm geometry=%d/26, locally supported=%d/26.\n", ...
        startTable.StartName(sIdx),startTable.StartValid(sIdx), ...
        startTable.Geometric200mmDirections(sIdx), ...
        startTable.LocallySupported200mmDirections(sIdx));
end
fprintf("Screen recommendation: %s.\n",recommendedStart);
fprintf("Saved Step 01N data and figure in results/progress1.\n");

function drawBox(ax,box)
    V=[box(1,1) box(2,1) box(3,1);box(1,1) box(2,1) box(3,2); ...
       box(1,1) box(2,2) box(3,1);box(1,1) box(2,2) box(3,2); ...
       box(1,2) box(2,1) box(3,1);box(1,2) box(2,1) box(3,2); ...
       box(1,2) box(2,2) box(3,1);box(1,2) box(2,2) box(3,2)];
    for a=1:7
        for b=a+1:8
            if nnz(V(a,:)~=V(b,:))==1
                plot3(ax,V([a b],1),V([a b],2),V([a b],3), ...
                    Color=[0.18 0.18 0.18],LineWidth=0.8, ...
                    HandleVisibility="off");
            end
        end
    end
end

function saveFigure(fig,folder,stem)
    axesHandles=findall(fig,"Type","axes");
    for k=1:numel(axesHandles)
        try, axesHandles(k).Toolbar.Visible="off"; catch, end
    end
    drawnow;
    exportgraphics(fig,fullfile(folder,stem+".png"),Resolution=300);
    savefig(fig,fullfile(folder,stem+".fig"));
end
