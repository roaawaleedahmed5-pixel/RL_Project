%% STEP 01O - CORRECTED ROBOT AND 200 mm TARGET-LINE VISUALIZATION
% Reads the completed Step 01O data only. No collision checks, trajectory
% generation, or new feasibility calculations are performed.
clear; clc; close all;

root=fileparts(fileparts(mfilename("fullpath")));
dataDir=fullfile(root,"results","progress1","data");
figDir=fullfile(root,"results","progress1","figures");
assert(isfolder(dataDir) && isfolder(figDir));

S=load(fullfile(dataDir,"P01O_200mm_Guide_Path.mat"), ...
    "stepTable","summaryTable","qStart","qEnd","qReady", ...
    "pStart","pEnd","pReady","targetEnd","direction", ...
    "workspaceBox_m","T_F_TCP");
qFingers=0.02*ones(2,1);

robot=loadrobot("frankaEmikaPanda",DataFormat="column");
robotTCP=copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp", ...
    "panda_link8",S.T_F_TCP);

targetPath=S.stepTable{:, ...
    ["TargetX_m" "TargetY_m" "TargetZ_m"]};
tcpPath=S.stepTable{:, ["TCP_X_m" "TCP_Y_m" "TCP_Z_m"]};
trackingError=S.stepTable.TrackingError_m;

colors.qRef=[0.00 0.42 0.78];
colors.qEnd=[0.10 0.62 0.31];
colors.qReady=[0.56 0.25 0.71];
colors.target=[0.88 0.25 0.10];
colors.actual=[0.95 0.58 0.10];
limits=[-0.15 0.72; -0.48 0.48; 0.00 0.85];

%% Figure 1: common workspace with all three robot skeletons
fig=figure(Color="white",Position=[70 70 1450 850]);
ax=axes(Parent=fig); hold(ax,"on");
drawBox(ax,S.workspaceBox_m,[0.32 0.32 0.32],1.0);

plotRobotSkeleton(ax,robotTCP,[S.qStart;qFingers],colors.qRef,"-", ...
    4.2,"Robot at qRef (task start)");
plotRobotSkeleton(ax,robotTCP,[S.qEnd;qFingers],colors.qEnd,"-", ...
    4.2,"Robot at qEnd (20 s)");
plotRobotSkeleton(ax,robotTCP,[S.qReady;qFingers],colors.qReady,"--", ...
    3.2,"Robot at qReady (guide)");

% Straight target line and arrow showing the motion direction.
plot3(ax,targetPath(:,1),targetPath(:,2),targetPath(:,3), ...
    Color=colors.target,LineWidth=3.2,DisplayName="200 mm target line");
delta=S.targetEnd-S.pStart;
quiver3(ax,S.pStart(1),S.pStart(2),S.pStart(3), ...
    delta(1),delta(2),delta(3),0,Color=colors.target, ...
    LineWidth=3.2,MaxHeadSize=0.18,AutoScale="off", ...
    DisplayName="Target direction");

% The checked constant joint-increment TCP path and guide continuation.
plot3(ax,tcpPath(:,1),tcpPath(:,2),tcpPath(:,3), ...
    Color=colors.actual,LineWidth=2.4,LineStyle="-.", ...
    DisplayName="TCP under constant joint increments");
plot3(ax,[S.targetEnd(1) S.pReady(1)], ...
    [S.targetEnd(2) S.pReady(2)],[S.targetEnd(3) S.pReady(3)], ...
    Color=colors.qReady,LineWidth=1.8,LineStyle=":", ...
    DisplayName="Continuation toward qReady TCP");

scatter3(ax,S.pStart(1),S.pStart(2),S.pStart(3),150, ...
    colors.qRef,"p","filled",DisplayName="TCP and target start");
scatter3(ax,S.targetEnd(1),S.targetEnd(2),S.targetEnd(3),110, ...
    colors.target,"^","filled",DisplayName="Target at 20 s");
scatter3(ax,S.pEnd(1),S.pEnd(2),S.pEnd(3),110, ...
    colors.qEnd,"o","filled",DisplayName="TCP at qEnd");
scatter3(ax,S.pReady(1),S.pReady(2),S.pReady(3),110, ...
    colors.qReady,"s","filled",DisplayName="TCP at qReady");

% Show the endpoint tracking error explicitly.
plot3(ax,[S.targetEnd(1) S.pEnd(1)], ...
    [S.targetEnd(2) S.pEnd(2)],[S.targetEnd(3) S.pEnd(3)], ...
    "r-",LineWidth=2.2,DisplayName="Endpoint tracking error");
midpoint=(S.targetEnd+S.pEnd)/2;
text(ax,midpoint(1),midpoint(2),midpoint(3)+0.025, ...
    sprintf("  %.1f mm error",1000*norm(S.pEnd-S.targetEnd)), ...
    Color=[0.75 0.05 0.05],FontWeight="bold",FontSize=11);

text(ax,S.pStart(1),S.pStart(2),S.pStart(3)+0.045,"qRef / target start", ...
    Color=colors.qRef,FontWeight="bold",HorizontalAlignment="center");
text(ax,S.targetEnd(1),S.targetEnd(2),S.targetEnd(3)+0.035, ...
    "target end",Color=colors.target,FontWeight="bold");
text(ax,S.pReady(1),S.pReady(2),S.pReady(3)-0.040, ...
    "qReady TCP",Color=colors.qReady,FontWeight="bold");

setWorkspaceView(ax,limits);
title(ax,{"Franka task geometry: qRef start, 200 mm moving target, and qReady guide", ...
    "Solid robots: start and 20 s endpoint; dashed robot: qReady guide"});
legend(ax,Location="eastoutside"); hold(ax,"off");
saveFigure(fig,figDir,"P01O_Task_Geometry_With_Robot");

%% Figure 2: actual robot model at qRef, qEnd, and qReady
fig=figure(Color="white",Position=[50 60 1700 670]);
layout=tiledlayout(fig,1,3,TileSpacing="compact",Padding="compact");
configurations={S.qStart,S.qEnd,S.qReady};
panelNames=["qRef: robot and target start", ...
    "qEnd: robot after 400 increments","qReady: guide configuration"];
panelColors=[colors.qRef;colors.qEnd;colors.qReady];

for panel=1:3
    ax=nexttile(layout);
    show(robot,[configurations{panel};qFingers],Parent=ax, ...
        Frames="off",Visuals="on",Collisions="off",PreservePlot=false);
    hold(ax,"on");
    drawBox(ax,S.workspaceBox_m,[0.35 0.35 0.35],0.8);
    plot3(ax,targetPath(:,1),targetPath(:,2),targetPath(:,3), ...
        Color=colors.target,LineWidth=3.0);
    quiver3(ax,S.pStart(1),S.pStart(2),S.pStart(3), ...
        delta(1),delta(2),delta(3),0,Color=colors.target, ...
        LineWidth=2.8,MaxHeadSize=0.18,AutoScale="off");
    scatter3(ax,S.pStart(1),S.pStart(2),S.pStart(3),90, ...
        colors.qRef,"p","filled");
    scatter3(ax,S.targetEnd(1),S.targetEnd(2),S.targetEnd(3),80, ...
        colors.target,"^","filled");
    if panel==2
        scatter3(ax,S.pEnd(1),S.pEnd(2),S.pEnd(3),80, ...
            colors.qEnd,"o","filled");
        plot3(ax,[S.targetEnd(1) S.pEnd(1)], ...
            [S.targetEnd(2) S.pEnd(2)],[S.targetEnd(3) S.pEnd(3)], ...
            "r-",LineWidth=2);
    elseif panel==3
        scatter3(ax,S.pReady(1),S.pReady(2),S.pReady(3),80, ...
            colors.qReady,"s","filled");
        plot3(ax,[S.targetEnd(1) S.pReady(1)], ...
            [S.targetEnd(2) S.pReady(2)],[S.targetEnd(3) S.pReady(3)], ...
            Color=colors.qReady,LineStyle=":",LineWidth=1.8);
    end
    setWorkspaceView(ax,limits);
    title(ax,panelNames(panel),Color=panelColors(panel,:), ...
        FontWeight="bold");
    hold(ax,"off");
end
title(layout,"Robot configurations relative to the same 200 mm target line");
saveFigure(fig,figDir,"P01O_Robot_Configurations_On_Target_Line");

fprintf("Corrected Step 01O visualizations saved.\n");
fprintf("Target direction: [%.4f %.4f %.4f].\n",S.direction);
fprintf("Endpoint TCP-to-target error shown: %.2f mm.\n", ...
    1000*norm(S.pEnd-S.targetEnd));

function plotRobotSkeleton(ax,robotTCP,qFull,color,lineStyle, ...
        lineWidth,label)
    bodyNames="panda_link"+(1:8);
    points=zeros(numel(bodyNames)+2,3);
    points(1,:)=[0 0 0];
    for k=1:numel(bodyNames)
        T=getTransform(robotTCP,qFull,bodyNames(k));
        points(k+1,:)=T(1:3,4)';
    end
    Ttcp=getTransform(robotTCP,qFull,"panda_tcp");
    points(end,:)=Ttcp(1:3,4)';
    plot3(ax,points(:,1),points(:,2),points(:,3), ...
        LineStyle=lineStyle,Color=color,LineWidth=lineWidth, ...
        DisplayName=label);
    scatter3(ax,points(2:end-1,1),points(2:end-1,2), ...
        points(2:end-1,3),32,color,"filled",HandleVisibility="off");
end

function setWorkspaceView(ax,limits)
    grid(ax,"on"); box(ax,"on");
    xlim(ax,limits(1,:)); ylim(ax,limits(2,:)); zlim(ax,limits(3,:));
    daspect(ax,[1 1 1]); axis(ax,"vis3d"); view(ax,135,24);
    xlabel(ax,"X (m)"); ylabel(ax,"Y (m)"); zlabel(ax,"Z (m)");
end

function drawBox(ax,box,color,lineWidth)
    V=[box(1,1) box(2,1) box(3,1);box(1,1) box(2,1) box(3,2); ...
       box(1,1) box(2,2) box(3,1);box(1,1) box(2,2) box(3,2); ...
       box(1,2) box(2,1) box(3,1);box(1,2) box(2,1) box(3,2); ...
       box(1,2) box(2,2) box(3,1);box(1,2) box(2,2) box(3,2)];
    first=true;
    for a=1:7
        for b=a+1:8
            if nnz(V(a,:)~=V(b,:))~=1, continue; end
            visibility="off";
            if first, visibility="on"; first=false; end
            plot3(ax,V([a b],1),V([a b],2),V([a b],3), ...
                Color=color,LineWidth=lineWidth, ...
                HandleVisibility=visibility,DisplayName="TA workspace box");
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
