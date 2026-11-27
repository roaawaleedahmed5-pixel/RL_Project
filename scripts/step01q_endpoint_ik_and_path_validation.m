%% STEP 01Q - OFFLINE ENDPOINT IK AND START/END ROBOT VALIDATION
% MATLAB R2025b. Solves an IK configuration for the endpoint of the
% confirmed qReady diagonal task and audits a simple joint interpolation.
% IK is used only for offline feasibility/visualization. It is not part of
% the RL observation, action, environment step, training, or evaluation.
clear; clc; close all;

root=fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(root,"src")));
dataDir=fullfile(root,"results","progress1","data");
figDir=fullfile(root,"results","progress1","figures");
assert(isfolder(dataDir) && isfolder(figDir));

%% Load the already validated task definition
taskFile=fullfile(dataDir,"P01P_Validated_Task_Start.mat");
assert(isfile(taskFile),"Run Step 01P before Step 01Q.");
S=load(taskFile,"qTaskStart","qFingers","qTaskStartFull", ...
    "targetStart","targetEnd","targetDirection","targetVelocity", ...
    "targetLineLength_m","workspaceBox_m","dt_s","maxSteps", ...
    "duration_s","maxIncrement_rad","positionTolerance_m", ...
    "T_F_TCP","targetStepTable");

qStart=S.qTaskStart(:);
qFingers=S.qFingers(:);
qStartFull=S.qTaskStartFull(:);
targetStart=S.targetStart(:);
targetEnd=S.targetEnd(:);
targetPath=[S.targetStepTable.TargetX_m, ...
    S.targetStepTable.TargetY_m,S.targetStepTable.TargetZ_m];
time_s=S.targetStepTable.Time_s;
nSamples=S.maxSteps+1;
finalAssessment_s=5;
sigmaMinScreen_m_per_rad=0.10;
conditionScreen=20;

robot=loadrobot("frankaEmikaPanda",DataFormat="column");
robotTCP=copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp", ...
    "panda_link8",S.T_F_TCP);
skipPairs=pandaCollisionSkipPairs(robot);

% Add the validated TCP as a fixed rigid body so MATLAB IK can target it.
robotIK=copy(robot);
tcpBody=rigidBody("panda_task_tcp");
tcpJoint=rigidBodyJoint("panda_task_tcp_fixed","fixed");
setFixedTransform(tcpJoint,S.T_F_TCP);
tcpBody.Joint=tcpJoint;
addBody(robotIK,tcpBody,"panda_link8");

lower=zeros(7,1); upper=zeros(7,1);
for j=1:7
    limits=getBody(robot,"panda_link"+j).Joint.PositionLimits;
    lower(j)=limits(1); upper(j)=limits(2);
end

%% Endpoint IK: constrain TCP position, leave orientation free
Tstart=getTransform(robotIK,qStartFull,"panda_task_tcp");
desiredPose=Tstart;
desiredPose(1:3,4)=targetEnd;
weights=[0 0 0 1 1 1];
ik=inverseKinematics("RigidBodyTree",robotIK);

% Deterministic nearby seeds reduce dependence on one local IK solution.
seedOffsets=[zeros(7,1), ...
    [0.10;-0.08;0.08;0.10;-0.08;0.06;-0.08], ...
    [-0.10;0.08;-0.08;-0.10;0.08;-0.06;0.08], ...
    [0.15;0;0.12;0;0.10;0;-0.12], ...
    [-0.15;0;-0.12;0;-0.10;0;0.12]];
nSeeds=size(seedOffsets,2);
candidateQ=zeros(7,nSeeds);
candidateError=inf(nSeeds,1);
candidateLimits=false(nSeeds,1);
candidateCollision=true(nSeeds,1);
candidateTravel=inf(nSeeds,1);

for k=1:nSeeds
    seedArm=min(max(qStart+seedOffsets(:,k),lower),upper);
    seedFull=[seedArm;qFingers];
    [qSolution,~]=ik("panda_task_tcp",desiredPose,weights,seedFull);
    qArm=qSolution(1:7);
    qFull=[qArm;qFingers];
    Tsolution=getTransform(robotTCP,qFull,"panda_tcp");
    candidateQ(:,k)=qArm;
    candidateError(k)=norm(Tsolution(1:3,4)-targetEnd);
    candidateLimits(k)=all(qArm>=lower-1e-10 & qArm<=upper+1e-10);
    [~,candidateCollision(k)]=listSelfCollisionPairs( ...
        robot,qFull,skipPairs);
    candidateTravel(k)=norm(qArm-qStart);
end

accurate=candidateError<=5e-4;
feasible=accurate & candidateLimits & ~candidateCollision;
assert(any(feasible),["No collision-free endpoint IK candidate reached " ...
    "the target within 0.5 mm. Inspect the candidate table."]);
score=candidateTravel+100*candidateError;
score(~feasible)=inf;
[~,selectedCandidate]=min(score);
qEnd=candidateQ(:,selectedCandidate);
qEndFull=[qEnd;qFingers];
Tend=getTransform(robotTCP,qEndFull,"panda_tcp");
tcpEnd=Tend(1:3,4);
endpointError_m=norm(tcpEnd-targetEnd);

candidateTable=table((1:nSeeds)',candidateError,candidateLimits, ...
    candidateCollision,candidateTravel,feasible, ...
    VariableNames=["Candidate","EndpointError_m","WithinJointLimits", ...
    "SelfCollision","JointTravelNorm_rad","Feasible"]);
candidateTable.Selected=(candidateTable.Candidate==selectedCandidate);

%% Offline baseline: constant joint interpolation from qReady to qIK
fraction=(0:S.maxSteps)'/S.maxSteps;
qPath=qStart'+fraction.*(qEnd-qStart)';
tcpPath=zeros(nSamples,3);
withinLimits=false(nSamples,1);
selfCollision=false(nSamples,1);
insideWorkspace=false(nSamples,1);
sigmaMin=zeros(nSamples,1);
conditionNumber=zeros(nSamples,1);

for k=1:nSamples
    qArm=qPath(k,:)';
    qFull=[qArm;qFingers];
    withinLimits(k)=all(qArm>=lower-1e-12 & qArm<=upper+1e-12);
    [~,selfCollision(k)]=listSelfCollisionPairs(robot,qFull,skipPairs);
    T=getTransform(robotTCP,qFull,"panda_tcp");
    J=geometricJacobian(robotTCP,qFull,"panda_tcp");
    sv=svd(J(4:6,1:7),"econ");
    tcpPath(k,:)=T(1:3,4)';
    sigmaMin(k)=sv(3);
    conditionNumber(k)=sv(1)/sv(3);
    insideWorkspace(k)=all(tcpPath(k,:)>=S.workspaceBox_m(:,1)'-1e-12 & ...
        tcpPath(k,:)<=S.workspaceBox_m(:,2)'+1e-12);
end

trackingError_m=vecnorm(tcpPath-targetPath,2,2);
dexterityPass=sigmaMin>=sigmaMinScreen_m_per_rad & ...
    conditionNumber<=conditionScreen;
jointIncrements=diff(qPath,1,1);
maxJointIncrement_rad=max(abs(jointIncrements),[],"all");
actionLimitPass=maxJointIncrement_rad<=S.maxIncrement_rad+1e-12;
assessmentMask=time_s>=S.duration_s-finalAssessment_s-1e-12;

allLimits=all(withinLimits);
anyCollision=any(selfCollision);
allTCPInsideWorkspace=all(insideWorkspace);
allDexterity=all(dexterityPass);
sequenceSafetyPass=allLimits && ~anyCollision && ...
    allTCPInsideWorkspace && allDexterity && actionLimitPass;
meanFinalError_m=mean(trackingError_m(assessmentMask));
maxFinalError_m=max(trackingError_m(assessmentMask));
finalWindowTolerancePass=all(trackingError_m(assessmentMask)<= ...
    S.positionTolerance_m+1e-12);

stepTable=table((0:S.maxSteps)',time_s,fraction, ...
    targetPath(:,1),targetPath(:,2),targetPath(:,3), ...
    tcpPath(:,1),tcpPath(:,2),tcpPath(:,3),trackingError_m, ...
    withinLimits,selfCollision,insideWorkspace,sigmaMin, ...
    conditionNumber,dexterityPass,assessmentMask, ...
    VariableNames=["StepIndex","Time_s","Fraction", ...
    "TargetX_m","TargetY_m","TargetZ_m","TCP_X_m","TCP_Y_m", ...
    "TCP_Z_m","TrackingError_m","WithinJointLimits", ...
    "SelfCollision","TCPInsideWorkspace","SigmaMin_m_per_rad", ...
    "ConditionNumber","DexterityPass","InFinalFiveSeconds"]);

jointTable=array2table(qPath,VariableNames=["J1_rad","J2_rad", ...
    "J3_rad","J4_rad","J5_rad","J6_rad","J7_rad"]);
jointTable=addvars(jointTable,(0:S.maxSteps)',time_s,Before=1, ...
    NewVariableNames=["StepIndex","Time_s"]);

summaryTable=table(selectedCandidate,endpointError_m, ...
    norm(qEnd-qStart),maxJointIncrement_rad,actionLimitPass, ...
    allLimits,anyCollision,allTCPInsideWorkspace,allDexterity, ...
    min(sigmaMin),max(conditionNumber),max(trackingError_m), ...
    meanFinalError_m,maxFinalError_m,finalWindowTolerancePass, ...
    sequenceSafetyPass,VariableNames=["SelectedIKCandidate", ...
    "EndpointError_m","JointTravelNorm_rad","MaxJointIncrement_rad", ...
    "ActionLimitPass","AllWithinJointLimits","AnySelfCollision", ...
    "AllTCPInsideWorkspace","AllDexterityPass", ...
    "MinimumSigma_m_per_rad","MaximumConditionNumber", ...
    "MaximumTrackingError_m","MeanFinalFiveSecondError_m", ...
    "MaxFinalFiveSecondError_m","FinalWindowTolerancePass", ...
    "SequenceSafetyPass"]);

writetable(candidateTable,fullfile(dataDir, ...
    "P01Q_Endpoint_IK_Candidates.csv"));
writetable(summaryTable,fullfile(dataDir, ...
    "P01Q_Endpoint_IK_Validation.csv"));
writetable(stepTable,fullfile(dataDir,"P01Q_IK_Path_Steps.csv"));
writetable(jointTable,fullfile(dataDir,"P01Q_IK_Path_Joints.csv"));
save(fullfile(dataDir,"P01Q_Endpoint_IK_And_Path.mat"), ...
    "qStart","qStartFull","qEnd","qEndFull","targetStart", ...
    "targetEnd","tcpEnd","targetPath","tcpPath","qPath", ...
    "candidateTable","summaryTable","stepTable","jointTable", ...
    "S","-v7.3");

%% Figure 1: both configurations in the same workspace (clear skeletons)
fig=figure(Color="white",Position=[60 60 1450 850]);
ax=axes(Parent=fig); hold(ax,"on");
drawBox(ax,S.workspaceBox_m,[0.35 0.35 0.35],1.2);
startJoints=jointPositions(robot,qStartFull);
endJoints=jointPositions(robot,qEndFull);
hStart=plot3(ax,startJoints(:,1),startJoints(:,2),startJoints(:,3), ...
    "-o",Color=[0.00 0.42 0.78],MarkerFaceColor=[0.00 0.42 0.78], ...
    LineWidth=4,MarkerSize=7,DisplayName="Robot at qReady (start)");
hEnd=plot3(ax,endJoints(:,1),endJoints(:,2),endJoints(:,3), ...
    "-o",Color=[0.08 0.62 0.28],MarkerFaceColor=[0.08 0.62 0.28], ...
    LineWidth=4,MarkerSize=7,DisplayName="Robot at endpoint IK");
hLine=plot3(ax,targetPath(:,1),targetPath(:,2),targetPath(:,3), ...
    Color=[0.90 0.20 0.06],LineWidth=5, ...
    DisplayName="200 mm moving-target line");
d=targetEnd-targetStart;
hArrow=quiver3(ax,targetStart(1),targetStart(2),targetStart(3), ...
    d(1),d(2),d(3),0,Color=[0.90 0.20 0.06],LineWidth=3, ...
    MaxHeadSize=0.22,AutoScale="off",DisplayName="[+X,+Y,-Z]");
hA=scatter3(ax,targetStart(1),targetStart(2),targetStart(3),150, ...
    [0.00 0.42 0.78],"p","filled",DisplayName="TCP/target start");
hB=scatter3(ax,targetEnd(1),targetEnd(2),targetEnd(3),120, ...
    [0.90 0.20 0.06],"^","filled",DisplayName="Target at 20 s");
hC=scatter3(ax,tcpEnd(1),tcpEnd(2),tcpEnd(3),100, ...
    [0.08 0.62 0.28],"filled",DisplayName="IK TCP endpoint");
setRobotView(ax);
title(ax,{"Offline endpoint IK for the confirmed diagonal task", ...
    sprintf("Endpoint position error %.3f mm",1000*endpointError_m)});
legend(ax,[hStart hEnd hLine hArrow hA hB hC],Location="eastoutside");
hold(ax,"off");
saveFigure(fig,figDir,"P01Q_Start_End_Robot_Overlay");

%% Figure 2: full robot models at the exact start and endpoint IK
fig=figure(Color="white",Position=[30 60 1650 780]);
tl=tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
configs={qStartFull,qEndFull};
titles={"START: qReady, TCP = target start", ...
    sprintf("END: offline IK, error = %.3f mm",1000*endpointError_m)};
for panel=1:2
    ax=nexttile(tl,panel);
    show(robot,configs{panel},Parent=ax,Frames="off",Visuals="on", ...
        Collisions="off",PreservePlot=false);
    hold(ax,"on");
    drawBox(ax,S.workspaceBox_m,[0.35 0.35 0.35],1.0);
    plot3(ax,targetPath(:,1),targetPath(:,2),targetPath(:,3), ...
        Color=[0.90 0.20 0.06],LineWidth=4);
    quiver3(ax,targetStart(1),targetStart(2),targetStart(3), ...
        d(1),d(2),d(3),0,Color=[0.90 0.20 0.06],LineWidth=2.5, ...
        MaxHeadSize=0.22,AutoScale="off");
    scatter3(ax,targetStart(1),targetStart(2),targetStart(3),110, ...
        [0.00 0.42 0.78],"p","filled");
    scatter3(ax,targetEnd(1),targetEnd(2),targetEnd(3),90, ...
        [0.90 0.20 0.06],"^","filled");
    setRobotView(ax); title(ax,titles{panel},FontWeight="bold");
    hold(ax,"off");
end
title(tl,"Same task line, two validated robot configurations", ...
    FontWeight="bold");
saveFigure(fig,figDir,"P01Q_Start_End_Robot_Models");

%% Figure 3: what constant joint interpolation would do
fig=figure(Color="white",Position=[100 100 1200 720]);
ax=axes(Parent=fig); hold(ax,"on");
patch(ax,[S.duration_s-finalAssessment_s S.duration_s S.duration_s ...
    S.duration_s-finalAssessment_s],[0 0 1 1]* ...
    1000*max([trackingError_m;S.positionTolerance_m])*1.15, ...
    [0.90 0.96 0.90],EdgeColor="none",FaceAlpha=0.65, ...
    DisplayName="Final five seconds");
plot(ax,time_s,1000*trackingError_m,LineWidth=2.5, ...
    Color=[0.08 0.42 0.75],DisplayName="Joint interpolation error");
yline(ax,1000*S.positionTolerance_m,"--",LineWidth=2, ...
    Color=[0.80 0.15 0.12],DisplayName="20 mm tolerance");
grid(ax,"on"); xlim(ax,[0 S.duration_s]);
xlabel(ax,"Time (s)"); ylabel(ax,"TCP-to-target error (mm)");
title(ax,"Offline IK interpolation baseline (not an RL result)");
legend(ax,Location="best"); hold(ax,"off");
saveFigure(fig,figDir,"P01Q_IK_Path_Tracking_Error");

fid=fopen(fullfile(dataDir,"P01Q_Endpoint_IK_Summary.txt"),"w");
assert(fid>0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,"Step 01Q: offline endpoint IK and path audit\n");
fprintf(fid,"IK use: feasibility and visualization only; never in the RL loop.\n");
fprintf(fid,"Start qReady (rad): [%.6f %.6f %.6f %.6f %.6f %.6f %.6f].\n",qStart);
fprintf(fid,"End IK (rad): [%.6f %.6f %.6f %.6f %.6f %.6f %.6f].\n",qEnd);
fprintf(fid,"Target start (m): [%.8f %.8f %.8f].\n",targetStart);
fprintf(fid,"Target end (m): [%.8f %.8f %.8f].\n",targetEnd);
fprintf(fid,"IK TCP end (m): [%.8f %.8f %.8f].\n",tcpEnd);
fprintf(fid,"Endpoint error: %.6f mm.\n",1000*endpointError_m);
fprintf(fid,"Target direction: [%.8f %.8f %.8f].\n",S.targetDirection);
fprintf(fid,"Episode: %.1f s; %.1f mm; speed %.4f m/s.\n", ...
    S.duration_s,1000*S.targetLineLength_m,norm(S.targetVelocity));
fprintf(fid,"Interpolation checks: limit %d; collision %d; box %d; dexterity %d; action %d.\n", ...
    allLimits,anyCollision,allTCPInsideWorkspace,allDexterity,actionLimitPass);
fprintf(fid,"Max joint increment: %.8f rad.\n",maxJointIncrement_rad);
fprintf(fid,"Final-five-second mean/max error: %.3f / %.3f mm; tolerance pass %d.\n", ...
    1000*meanFinalError_m,1000*maxFinalError_m,finalWindowTolerancePass);
fprintf(fid,"Sequence safety pass: %d.\n",sequenceSafetyPass);

fprintf("Step 01Q endpoint IK and path validation complete.\n");
fprintf("Endpoint IK error=%.3f mm; collision-free endpoint=%d.\n", ...
    1000*endpointError_m,~candidateCollision(selectedCandidate));
fprintf("Path: limits=%d, collision=%d, box=%d, dexterity=%d, action=%d.\n", ...
    allLimits,anyCollision,allTCPInsideWorkspace,allDexterity,actionLimitPass);
fprintf("Final 5 s mean/max error=%.2f/%.2f mm; tolerance pass=%d.\n", ...
    1000*meanFinalError_m,1000*maxFinalError_m,finalWindowTolerancePass);
fprintf("Saved Step 01Q data and figures in results/progress1.\n");

function P=jointPositions(robot,qFull)
    names=["panda_link0","panda_link1","panda_link2", ...
        "panda_link3","panda_link4","panda_link5", ...
        "panda_link6","panda_link7","panda_link8"];
    P=zeros(numel(names),3);
    for i=1:numel(names)
        T=getTransform(robot,qFull,names(i));
        P(i,:)=T(1:3,4)';
    end
end

function setRobotView(ax)
    grid(ax,"on"); box(ax,"on");
    xlim(ax,[-0.15 0.72]); ylim(ax,[-0.48 0.48]); zlim(ax,[0 0.85]);
    daspect(ax,[1 1 1]); axis(ax,"vis3d"); view(ax,135,24);
    xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
end

function drawBox(ax,box,color,lineWidth)
    V=[box(1,1) box(2,1) box(3,1);box(1,1) box(2,1) box(3,2); ...
       box(1,1) box(2,2) box(3,1);box(1,1) box(2,2) box(3,2); ...
       box(1,2) box(2,1) box(3,1);box(1,2) box(2,1) box(3,2); ...
       box(1,2) box(2,2) box(3,1);box(1,2) box(2,2) box(3,2)];
    for a=1:7
        for b=a+1:8
            if nnz(V(a,:)~=V(b,:))~=1, continue; end
            plot3(ax,V([a b],1),V([a b],2),V([a b],3), ...
                Color=color,LineWidth=lineWidth,HandleVisibility="off");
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
