%% STEP 01O - 200 mm GUIDE-PATH FEASIBILITY FROM qRef TOWARD qReady
% MATLAB R2025b. The target follows the straight TCP chord from qRef toward
% qReady. A constant joint-increment interpolation is screened offline as a
% hand-constructed feasibility sequence. It is not an RL policy, training
% result, environment controller, or IK solution.
clear; clc; close all;

root=fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(root,"src")));
dataDir=fullfile(root,"results","progress1","data");
figDir=fullfile(root,"results","progress1","figures");
assert(isfolder(dataDir) && isfolder(figDir));

%% Fixed settings and confirmed project choices
dt_s=0.05;
maxSteps=400;
duration_s=dt_s*maxSteps;
maxIncrement_rad=0.01;
targetSpeed_mps=0.01;
lineLength_m=targetSpeed_mps*duration_s;
positionTolerance_m=0.02;
finalAssessment_s=5;
workspaceBox_m=[0.30 0.65; -0.30 0.30; 0.15 0.60];
fingerPosition_m=0.02;
sigmaMinScreen_m_per_rad=0.10;
conditionScreen=20;
assert(abs(duration_s-20)<1e-12 && abs(lineLength_m-0.20)<1e-12);

ref=load(fullfile(dataDir,"P01_Validated_Reference.mat"), ...
    "qRef","validReference");
tcp=load(fullfile(dataDir,"P01i_Position_Jacobian_Analysis.mat"), ...
    "T_F_TCP");
assert(ref.validReference && numel(ref.qRef)==9);
qStart=ref.qRef(1:7);
qReady=[0;-0.785;0;-2.356;0;1.571;0.785];
qFingers=fingerPosition_m*ones(2,1);
T_F_TCP=tcp.T_F_TCP;

robot=loadrobot("frankaEmikaPanda",DataFormat="column");
robotTCP=copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp", ...
    "panda_link8",T_F_TCP);
skipPairs=pandaCollisionSkipPairs(robot);

lower=zeros(7,1); upper=zeros(7,1);
for j=1:7
    limits=getBody(robot,"panda_link"+j).Joint.PositionLimits;
    lower(j)=limits(1); upper(j)=limits(2);
end

pStart=tcpPosition(robotTCP,[qStart;qFingers]);
pReady=tcpPosition(robotTCP,[qReady;qFingers]);
guideVector=pReady-pStart;
guideDistance_m=norm(guideVector);
assert(guideDistance_m>lineLength_m, ...
    "qReady TCP must be farther than the 200 mm target endpoint.");
direction=guideVector/guideDistance_m;
targetEnd=pStart+lineLength_m*direction;

% Find the point on the qRef-to-qReady joint interpolation whose TCP has
% advanced exactly 200 mm along the straight target direction.
tauGrid=linspace(0,1,1001)';
projectionGrid=zeros(size(tauGrid));
for k=1:numel(tauGrid)
    q=qStart+tauGrid(k)*(qReady-qStart);
    p=tcpPosition(robotTCP,[q;qFingers]);
    projectionGrid(k)=dot(p-pStart,direction);
end
crossing=find(projectionGrid>=lineLength_m,1,"first");
assert(~isempty(crossing) && crossing>1, ...
    "Joint interpolation did not cross the 200 mm target plane.");
bracket=tauGrid([crossing-1 crossing]);
projectionFunction=@(tau) tcpProjection(tau,robotTCP,qStart, ...
    qReady,qFingers,pStart,direction)-lineLength_m;
tauEnd=fzero(projectionFunction,bracket);
qEnd=qStart+tauEnd*(qReady-qStart);
pEnd=tcpPosition(robotTCP,[qEnd;qFingers]);

time_s=(0:maxSteps)'*dt_s;
fraction=(0:maxSteps)'/maxSteps;
qPath=qStart'+fraction.*(qEnd-qStart)';
targetPath=pStart'+fraction.*(targetEnd-pStart)';
nSamples=maxSteps+1;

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
    singularValues=svd(J(4:6,1:7),"econ");
    tcpPath(k,:)=T(1:3,4)';
    sigmaMin(k)=singularValues(3);
    conditionNumber(k)=singularValues(1)/singularValues(3);
    insideWorkspace(k)=all(tcpPath(k,:)>=workspaceBox_m(:,1)'-1e-12 & ...
        tcpPath(k,:)<=workspaceBox_m(:,2)'+1e-12);
end

targetInsideWorkspace=all(targetPath>=workspaceBox_m(:,1)'-1e-12 & ...
    targetPath<=workspaceBox_m(:,2)'+1e-12,2);
trackingError_m=vecnorm(tcpPath-targetPath,2,2);
dexterityPass=sigmaMin>=sigmaMinScreen_m_per_rad & ...
    conditionNumber<=conditionScreen;
jointIncrements=diff(qPath,1,1);
maxJointIncrement_rad=max(abs(jointIncrements),[],"all");
actionLimitPass=maxJointIncrement_rad<=maxIncrement_rad+1e-12;
assessmentMask=time_s>=duration_s-finalAssessment_s-1e-12;

allLimits=all(withinLimits);
anyCollision=any(selfCollision);
allRobotInsideWorkspace=all(insideWorkspace);
allTargetInsideWorkspace=all(targetInsideWorkspace);
allDexterity=all(dexterityPass);
meanFinalError_m=mean(trackingError_m(assessmentMask));
maxFinalError_m=max(trackingError_m(assessmentMask));
finalWindowTolerancePass=all(trackingError_m(assessmentMask)<= ...
    positionTolerance_m+1e-12);
sequenceSafetyPass=allLimits && ~anyCollision && ...
    allRobotInsideWorkspace && allDexterity && actionLimitPass;

stepTable=table((0:maxSteps)',time_s,fraction, ...
    targetPath(:,1),targetPath(:,2),targetPath(:,3), ...
    tcpPath(:,1),tcpPath(:,2),tcpPath(:,3), ...
    trackingError_m,withinLimits,selfCollision,insideWorkspace, ...
    targetInsideWorkspace,sigmaMin,conditionNumber,dexterityPass, ...
    assessmentMask,VariableNames=["StepIndex", ...
    "Time_s","Fraction","TargetX_m","TargetY_m","TargetZ_m", ...
    "TCP_X_m","TCP_Y_m","TCP_Z_m","TrackingError_m", ...
    "WithinJointLimits","SelfCollision","TCPInsideWorkspace", ...
    "TargetInsideWorkspace","SigmaMin_m_per_rad", ...
    "ConditionNumber","DexterityPass","InFinalFiveSeconds"]);

jointTable=array2table(qPath,VariableNames=["J1_rad","J2_rad", ...
    "J3_rad","J4_rad","J5_rad","J6_rad","J7_rad"]);
jointTable=addvars(jointTable,(0:maxSteps)',time_s, ...
    Before=1,NewVariableNames=["StepIndex","Time_s"]);

summaryTable=table(guideDistance_m,tauEnd,lineLength_m,duration_s, ...
    direction(1),direction(2),direction(3), ...
    pStart(1),pStart(2),pStart(3), ...
    targetEnd(1),targetEnd(2),targetEnd(3), ...
    pEnd(1),pEnd(2),pEnd(3),norm(pEnd-targetEnd), ...
    maxJointIncrement_rad,actionLimitPass,allLimits,anyCollision, ...
    allRobotInsideWorkspace,allTargetInsideWorkspace,allDexterity, ...
    min(sigmaMin),max(conditionNumber),max(trackingError_m), ...
    meanFinalError_m,maxFinalError_m,finalWindowTolerancePass, ...
    sequenceSafetyPass,VariableNames=["GuideTCPDistance_m", ...
    "JointInterpolationFraction","TargetLineLength_m","Duration_s", ...
    "DirectionX","DirectionY","DirectionZ","StartX_m","StartY_m", ...
    "StartZ_m","TargetEndX_m","TargetEndY_m","TargetEndZ_m", ...
    "SequenceEndX_m","SequenceEndY_m","SequenceEndZ_m", ...
    "EndpointTrackingError_m","MaxJointIncrement_rad", ...
    "ActionLimitPass","AllWithinJointLimits","AnySelfCollision", ...
    "AllTCPInsideWorkspace","AllTargetInsideWorkspace", ...
    "AllDexterityPass","MinimumSigma_m_per_rad", ...
    "MaximumConditionNumber","MaximumTrackingError_m", ...
    "MeanFinalFiveSecondError_m","MaxFinalFiveSecondError_m", ...
    "FinalWindowTolerancePass","SequenceSafetyPass"]);

writetable(summaryTable,fullfile(dataDir, ...
    "P01O_200mm_Guide_Path_Summary.csv"));
writetable(stepTable,fullfile(dataDir, ...
    "P01O_200mm_Guide_Path_Steps.csv"));
writetable(jointTable,fullfile(dataDir, ...
    "P01O_200mm_Guide_Path_Joints.csv"));
save(fullfile(dataDir,"P01O_200mm_Guide_Path.mat"), ...
    "summaryTable","stepTable","jointTable","qStart","qReady", ...
    "qEnd","pStart","pReady","targetEnd","pEnd","direction", ...
    "tauEnd","workspaceBox_m","dt_s","maxSteps", ...
    "maxIncrement_rad","positionTolerance_m","T_F_TCP","-v7.3");

%% Figure 1: target line and checked TCP sequence
fig=figure(Color="white",Position=[100 100 1150 780]);
ax=axes(Parent=fig); hold(ax,"on");
plot3(ax,targetPath(:,1),targetPath(:,2),targetPath(:,3), ...
    "k--",LineWidth=2.5,DisplayName="Straight moving target");
surface(ax,[tcpPath(:,1) tcpPath(:,1)]', ...
    [tcpPath(:,2) tcpPath(:,2)]',[tcpPath(:,3) tcpPath(:,3)]', ...
    [trackingError_m trackingError_m]',FaceColor="none", ...
    EdgeColor="interp",LineWidth=3,DisplayName="TCP joint interpolation");
scatter3(ax,pStart(1),pStart(2),pStart(3),130,"k","p","filled", ...
    DisplayName="qRef start");
scatter3(ax,targetEnd(1),targetEnd(2),targetEnd(3),90, ...
    [0.10 0.60 0.27],"filled",DisplayName="Target endpoint");
grid(ax,"on");
% Explicit limits prevent a nearly zero Y range from collapsing the 3-D view.
xlim(ax,[0.25 0.68]); ylim(ax,[-0.22 0.22]); zlim(ax,[0.35 0.65]);
daspect(ax,[1 1 1]); axis(ax,"vis3d"); view(ax,132,24); colormap(ax,turbo);
cb=colorbar(ax); cb.Label.String="TCP-to-target error (m)";
xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
title(ax,"200 mm target chord and qRef-to-qReady guide interpolation");
legend(ax,Location="bestoutside"); hold(ax,"off");
saveFigure(fig,figDir,"P01O_200mm_Guide_Path_3D");

%% Figure 2: tracking error and assessment window
fig=figure(Color="white",Position=[100 100 1150 720]);
ax=axes(Parent=fig); hold(ax,"on");
patch(ax,[duration_s-finalAssessment_s duration_s duration_s ...
    duration_s-finalAssessment_s],[0 0 1000*max([trackingError_m; ...
    positionTolerance_m])*1.15 1000*max([trackingError_m; ...
    positionTolerance_m])*1.15],[0.90 0.96 0.90], ...
    EdgeColor="none",FaceAlpha=0.65,DisplayName="Final five seconds");
plot(ax,time_s,1000*trackingError_m,LineWidth=2.3, ...
    Color=[0.08 0.42 0.75],DisplayName="TCP-to-target error");
yline(ax,1000*positionTolerance_m,"--",LineWidth=1.8, ...
    Color=[0.80 0.15 0.12],DisplayName="20 mm tolerance");
grid(ax,"on"); xlim(ax,[0 duration_s]);
xlabel(ax,"Simulated time (s)"); ylabel(ax,"Position error (mm)");
title(ax,"Offline guide sequence error (not an RL result)");
legend(ax,Location="best"); hold(ax,"off");
saveFigure(fig,figDir,"P01O_200mm_Guide_Path_Error");

fid=fopen(fullfile(dataDir,"P01O_200mm_Guide_Path_Summary.txt"),"w");
assert(fid>0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,"Step 01O: 200 mm qRef-to-qReady guide-path feasibility\n");
fprintf(fid,"TCP start and target start (m): [%.8f %.8f %.8f].\n",pStart);
fprintf(fid,"Target direction: [%.8f %.8f %.8f].\n",direction);
fprintf(fid,"Target endpoint (m): [%.8f %.8f %.8f].\n",targetEnd);
fprintf(fid,"Guide qReady TCP distance: %.3f mm; interpolation fraction: %.6f.\n", ...
    1000*guideDistance_m,tauEnd);
fprintf(fid,"Constant joint increment maximum: %.6f rad; limit %.6f rad; pass %d.\n", ...
    maxJointIncrement_rad,maxIncrement_rad,actionLimitPass);
fprintf(fid,"Limits pass %d; any collision %d; TCP box pass %d; target box pass %d.\n", ...
    allLimits,anyCollision,allRobotInsideWorkspace,allTargetInsideWorkspace);
fprintf(fid,"Dexterity pass %d; minimum sigma %.6f m/rad; maximum condition %.6f.\n", ...
    allDexterity,min(sigmaMin),max(conditionNumber));
fprintf(fid,"Maximum TCP-to-target error: %.3f mm.\n",1000*max(trackingError_m));
fprintf(fid,"Final five seconds: mean %.3f mm; maximum %.3f mm; tolerance pass %d.\n", ...
    1000*meanFinalError_m,1000*maxFinalError_m,finalWindowTolerancePass);
fprintf(fid,"Sequence safety pass: %d.\n",sequenceSafetyPass);
fprintf(fid,"This is an offline hand-constructed feasibility sequence, not an RL result.\n");

fprintf("Step 01O 200 mm guide-path screen complete.\n");
fprintf("Safety pass=%d; max joint increment=%.4f rad; collision=%d.\n", ...
    sequenceSafetyPass,maxJointIncrement_rad,anyCollision);
fprintf("Max tracking error=%.2f mm; final-window max=%.2f mm; tolerance pass=%d.\n", ...
    1000*max(trackingError_m),1000*maxFinalError_m,finalWindowTolerancePass);
fprintf("Saved Step 01O data and figures in results/progress1.\n");

function p=tcpPosition(robotTCP,qFull)
    T=getTransform(robotTCP,qFull,"panda_tcp");
    p=T(1:3,4);
end

function projection=tcpProjection(tau,robotTCP,qStart,qReady, ...
        qFingers,pStart,direction)
    q=qStart+tau*(qReady-qStart);
    p=tcpPosition(robotTCP,[q;qFingers]);
    projection=dot(p-pStart,direction);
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
