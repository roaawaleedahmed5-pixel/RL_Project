%% STEP 01S - CONSOLIDATE PROGRESS 1 REQUIREMENT 1 EVIDENCE
% Extracts submission-ready data and figures for robot setup only:
%   1) Panda loaded and visualised,
%   2) fingertip-center TCP identified,
%   3) FK for the model home and final project home/task start.
% This script does not write the report and contains no RL environment code.
clear; clc; close all;

root=fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(root,"src")));
dataDir=fullfile(root,"results","progress1","data");
figDir=fullfile(root,"results","progress1","figures");
assert(isfolder(dataDir) && isfolder(figDir));

%% Load validated evidence
ref=load(fullfile(dataDir,"P01_Validated_Reference.mat"), ...
    "qOriginal","qRef","validReference");
task=load(fullfile(dataDir,"P01P_Validated_Task_Start.mat"), ...
    "qTaskStartFull","T_F_TCP");
assert(ref.validReference);

robot=loadrobot("frankaEmikaPanda",DataFormat="column");
robotTCP=copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp", ...
    "panda_link8",task.T_F_TCP);
skipPairs=pandaCollisionSkipPairs(robot);

qModelHome=homeConfiguration(robot);
assert(norm(qModelHome-ref.qOriginal)<1e-12, ...
    "Stored original home differs from the current model home.");
qHistoricalRef=ref.qRef(:);
qTaskStart=task.qTaskStartFull(:);

configuration=["MATLAB model home";"Validated qRef";"Final qReady"];
role=["Original home - rejected"; ...
    "Historical collision-free reference"; ...
    "Selected project home and task start"];
Q=[qModelHome';qHistoricalRef';qTaskStart'];
nConfig=size(Q,1);

bodyNames=["panda_link1","panda_link2","panda_link3", ...
    "panda_link4","panda_link5","panda_link6","panda_link7", ...
    "panda_leftfinger","panda_rightfinger"];
lower=zeros(9,1); upper=zeros(9,1);
for j=1:9
    limits=getBody(robot,bodyNames(j)).Joint.PositionLimits;
    lower(j)=limits(1); upper(j)=limits(2);
end

tcpPosition=zeros(nConfig,3);
tcpQuaternion=zeros(nConfig,4);
tcpRotation=zeros(3,3,nConfig);
tcpTransform=zeros(4,4,nConfig);
flangePosition=zeros(nConfig,3);
withinLimits=false(nConfig,1);
selfCollision=false(nConfig,1);
collisionPairs=strings(nConfig,1);

for k=1:nConfig
    q=Q(k,:)';
    withinLimits(k)=all(q>=lower-1e-12 & q<=upper+1e-12);
    [pairs,selfCollision(k)]=listSelfCollisionPairs(robot,q,skipPairs);
    if isempty(pairs)
        collisionPairs(k)="None";
    else
        collisionPairs(k)=strjoin(pairs.BodyA+" <-> "+pairs.BodyB,"; ");
    end
    Ttcp=getTransform(robotTCP,q,"panda_tcp");
    Tflange=getTransform(robot,q,"panda_link8");
    tcpTransform(:,:,k)=Ttcp;
    tcpRotation(:,:,k)=Ttcp(1:3,1:3);
    tcpPosition(k,:)=Ttcp(1:3,4)';
    tcpQuaternion(k,:)=rotm2quat(Ttcp(1:3,1:3));
    flangePosition(k,:)=Tflange(1:3,4)';
end

selectedForProject=[false;false;true];
configurationValid=withinLimits & ~selfCollision;
assert(selfCollision(1), ...
    "The model home was expected to reproduce the documented collision.");
assert(configurationValid(2) && configurationValid(3));

summaryTable=table(configuration,role, ...
    Q(:,1),Q(:,2),Q(:,3),Q(:,4),Q(:,5),Q(:,6),Q(:,7), ...
    Q(:,8),Q(:,9),tcpPosition(:,1),tcpPosition(:,2),tcpPosition(:,3), ...
    tcpQuaternion(:,1),tcpQuaternion(:,2),tcpQuaternion(:,3), ...
    tcpQuaternion(:,4),withinLimits,selfCollision,collisionPairs, ...
    configurationValid,selectedForProject, ...
    VariableNames=["Configuration","Role", ...
    "J1_rad","J2_rad","J3_rad","J4_rad","J5_rad","J6_rad", ...
    "J7_rad","LeftFinger_m","RightFinger_m", ...
    "TCP_X_m","TCP_Y_m","TCP_Z_m", ...
    "TCP_QuatW","TCP_QuatX","TCP_QuatY","TCP_QuatZ", ...
    "WithinJointLimits","SelfCollision","CollisionPairs", ...
    "ConfigurationValid","SelectedForProject"]);

% Long-format homogeneous transforms are convenient for documentation and
% avoid hiding orientation behind a particular Euler-angle convention.
transformRows=cell(nConfig,1);
for k=1:nConfig
    row=repelem((1:4)',4);
    column=repmat((1:4)',4,1);
    value=reshape(tcpTransform(:,:,k)',[],1);
    transformRows{k}=table(repmat(configuration(k),16,1),row,column,value, ...
        VariableNames=["Configuration","MatrixRow","MatrixColumn","Value"]);
end
transformTable=vertcat(transformRows{:});

writetable(summaryTable,fullfile(dataDir, ...
    "P01S_Requirement1_Configuration_And_FK.csv"));
writetable(transformTable,fullfile(dataDir, ...
    "P01S_Requirement1_TCP_Transforms.csv"));
save(fullfile(dataDir,"P01S_Requirement1_Evidence.mat"), ...
    "summaryTable","transformTable","tcpTransform","tcpPosition", ...
    "tcpQuaternion","tcpRotation","flangePosition","Q", ...
    "configuration","role","task","-v7.3");

%% Figure 1: required home and final task-start comparison
fig=figure(Color="white",Position=[40 70 1600 760]);
tl=tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
panelIndex=[1 3];
panelTitle=[ ...
    "MATLAB model home - rejected: self-collision detected", ...
    "Final qReady - selected project home and task start"];
for panel=1:2
    k=panelIndex(panel);
    ax=nexttile(tl,panel);
    show(robot,Q(k,:)',Parent=ax,Frames="off",Visuals="on", ...
        Collisions="off",PreservePlot=false);
    hold(ax,"on");
    drawFrame(ax,tcpTransform(:,:,k),0.055,"TCP");
    scatter3(ax,tcpPosition(k,1),tcpPosition(k,2),tcpPosition(k,3), ...
        90,[0.50 0.10 0.70],"filled");
    text(ax,tcpPosition(k,1),tcpPosition(k,2),tcpPosition(k,3)+0.055, ...
        sprintf("TCP [%.3f, %.3f, %.3f] m",tcpPosition(k,:)), ...
        Color=[0.30 0.05 0.50],FontWeight="bold", ...
        HorizontalAlignment="center");
    setRobotView(ax); title(ax,panelTitle(panel),FontWeight="bold");
    hold(ax,"off");
end
title(tl,"Progress 1 Requirement 1: robot home and task-start FK", ...
    FontWeight="bold");
saveFigure(fig,figDir,"P01S_Requirement1_Home_And_Task_Start");

%% Figure 2: identify flange and fingertip-center TCP at qReady
k=3;
fig=figure(Color="white",Position=[100 80 1200 800]);
ax=axes(Parent=fig);
show(robot,Q(k,:)',Parent=ax,Frames="off",Visuals="on", ...
    Collisions="off",PreservePlot=false);
hold(ax,"on");
Tflange=getTransform(robot,Q(k,:)',"panda_link8");
drawFrame(ax,Tflange,0.050,"Flange / panda\_link8");
drawFrame(ax,tcpTransform(:,:,k),0.065,"Fingertip-center TCP");
hOffset=plot3(ax,[flangePosition(k,1) tcpPosition(k,1)], ...
    [flangePosition(k,2) tcpPosition(k,2)], ...
    [flangePosition(k,3) tcpPosition(k,3)],"--", ...
    Color=[0.50 0.10 0.70],LineWidth=2.5, ...
    DisplayName="Fixed flange-to-TCP transform");
hTCP=scatter3(ax,tcpPosition(k,1),tcpPosition(k,2),tcpPosition(k,3), ...
    110,[0.50 0.10 0.70],"filled",DisplayName="Measurement TCP");
setRobotView(ax);
xlim(ax,[0.10 0.55]); ylim(ax,[-0.24 0.24]); zlim(ax,[0.30 0.72]);
title(ax,{"Identified end-effector measurement frame", ...
    "Validated fingertip-center TCP attached rigidly to panda\_link8"});
legend(ax,[hOffset hTCP],Location="eastoutside");
hold(ax,"off");
saveFigure(fig,figDir,"P01S_Requirement1_TCP_Frame_Identification");

%% Concise evidence summary (not a report)
fid=fopen(fullfile(dataDir,"P01S_Requirement1_Evidence_Summary.txt"),"w");
assert(fid>0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,"Progress 1 Requirement 1 consolidated evidence\n");
fprintf(fid,"Robot: frankaEmikaPanda; data format: column.\n");
fprintf(fid,"Measurement frame: validated fingertip-center TCP.\n");
fprintf(fid,"T_F_TCP translation (m): [%.4f %.4f %.4f].\n", ...
    task.T_F_TCP(1:3,4));
for k=1:nConfig
    fprintf(fid,"\n%s\n",configuration(k));
    fprintf(fid,"  Role: %s.\n",role(k));
    fprintf(fid,"  Arm q (rad): [%.6f %.6f %.6f %.6f %.6f %.6f %.6f].\n",Q(k,1:7));
    fprintf(fid,"  Fingers (m): [%.3f %.3f].\n",Q(k,8:9));
    fprintf(fid,"  TCP position (m): [%.8f %.8f %.8f].\n",tcpPosition(k,:));
    fprintf(fid,"  TCP quaternion WXYZ: [%.8f %.8f %.8f %.8f].\n",tcpQuaternion(k,:));
    fprintf(fid,"  Limits %d; self-collision %d; valid %d; selected %d.\n", ...
        withinLimits(k),selfCollision(k),configurationValid(k),selectedForProject(k));
    fprintf(fid,"  Collision pairs: %s.\n",collisionPairs(k));
end
fprintf(fid,"\nFinal convention: qReady is both project home and task start.\n");
fprintf(fid,"The default model home is retained only as documented rejected evidence.\n");

fprintf("Step 01S Requirement 1 evidence consolidation complete.\n");
fprintf("Model home: collision=%d, selected=%d.\n", ...
    selfCollision(1),selectedForProject(1));
fprintf("qRef: collision=%d, valid=%d, historical=1.\n", ...
    selfCollision(2),configurationValid(2));
fprintf("qReady: collision=%d, valid=%d, selected home/task start=%d.\n", ...
    selfCollision(3),configurationValid(3),selectedForProject(3));
fprintf("Saved Requirement 1 data and figures in results/progress1.\n");

function drawFrame(ax,T,scale,labelText)
    p=T(1:3,4); R=T(1:3,1:3);
    colors=[0.90 0.12 0.08;0.05 0.62 0.20;0.08 0.25 0.90];
    for i=1:3
        quiver3(ax,p(1),p(2),p(3),scale*R(1,i),scale*R(2,i), ...
            scale*R(3,i),0,Color=colors(i,:),LineWidth=2.3, ...
            MaxHeadSize=0.35,AutoScale="off",HandleVisibility="off");
    end
    text(ax,p(1),p(2),p(3),"  "+labelText,FontWeight="bold", ...
        Color=[0.18 0.18 0.18],Interpreter="none");
end

function setRobotView(ax)
    grid(ax,"on"); box(ax,"on"); axis(ax,"vis3d");
    xlim(ax,[-0.15 0.72]); ylim(ax,[-0.48 0.48]); zlim(ax,[0 0.85]);
    daspect(ax,[1 1 1]); view(ax,135,24);
    xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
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
