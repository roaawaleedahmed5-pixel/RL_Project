
%% STEP 01H - TCP FORWARD KINEMATICS AND JACOBIAN
% Project: Moving-Target Tracking using RL
% MATLAB: R2025b

clear; clc; close all;

%% 1. Project setup

root = fileparts(fileparts(mfilename("fullpath")));

addpath(fullfile(root,"src","robot"));

figureDir = fullfile(root, ...
    "results","progress1","figures");

dataDir = fullfile(root, ...
    "results","progress1","data");

if ~isfolder(figureDir), mkdir(figureDir); end
if ~isfolder(dataDir), mkdir(dataDir); end

%% 2. Load Panda and saved configurations

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

referenceData = load(fullfile(dataDir, ...
    "P01_Validated_Reference.mat"),"qRef");

tcpData = load(fullfile(dataDir, ...
    "P01_EndEffector_Inspection.mat"),"T_F_TCP");

qRef = referenceData.qRef(:);
T_F_TCP = tcpData.T_F_TCP;

qArm = qRef(1:7);
qGripper = qRef(8:9);

%% 3. TCP forward kinematics

[T_B_TCP,T_B_F,qFull] = ...
    forwardKinematicsTCP(robot,qArm,T_F_TCP,qGripper);

disp("=== TCP FORWARD KINEMATICS ===");

disp("Base to Flange:");
disp(T_B_F);

disp("Base to TCP:");
disp(T_B_TCP);

pTCP = T_B_TCP(1:3,4);

fprintf("TCP position [m]: %.6f %.6f %.6f\n", ...
    pTCP(1),pTCP(2),pTCP(3));

%% 4. Calculate analytical Jacobians

jac = getTCPJacobian( ...
    robot,qArm,T_F_TCP,qGripper);

JFlange = jac.JFlange;
JShifted = jac.JShifted;
JDirect = jac.JDirect;

disp("=== JACOBIAN DIMENSIONS ===");

fprintf("Full flange Jacobian: %d x %d\n", ...
    size(jac.JFlangeFull,1), ...
    size(jac.JFlangeFull,2));

fprintf("Flange arm Jacobian: %d x %d\n", ...
    size(JFlange,1),size(JFlange,2));

fprintf("TCP shifted Jacobian: %d x %d\n", ...
    size(JShifted,1),size(JShifted,2));

fprintf("TCP direct Jacobian: %d x %d\n", ...
    size(jac.JDirectFull,1), ...
    size(jac.JDirectFull,2));

fprintf("Gripper columns norm: %.3e\n", ...
    jac.GripperColumnNorm);

fprintf("Method A vs Method B: %.3e\n", ...
    jac.MethodDifference);

assert(jac.MethodDifference < 1e-8, ...
    "The two analytical Jacobians do not agree.");

%% 5. Validate using central finite differences

hValues = [ ...
    1e-3, ...
    3e-4, ...
    1e-4, ...
    3e-5, ...
    1e-5, ...
    3e-6, ...
    1e-6];

[Jnum,errorTable,JnumByStep] = ...
    validateTCPJacobian( ...
    robot,qArm,T_F_TCP,JDirect, ...
    qGripper,hValues);

disp("=== FINITE DIFFERENCE VALIDATION ===");
disp(errorTable);

%% 6. Compare analytical and numerical methods

E_AB = JShifted-JDirect;
E_FD = JDirect-Jnum;

fprintf("\nMethod A vs Method B: %.3e\n", ...
    norm(E_AB,"fro"));

fprintf("Method B vs Finite Difference: %.3e\n", ...
    norm(E_FD,"fro"));

%% 7. Analyze rank and singular values

singularValues = svd(JDirect);

jacobianRank = rank(JDirect);
nullity = 7-jacobianRank;

if singularValues(end) > eps
    conditionNumber = ...
        singularValues(1)/singularValues(end);
else
    conditionNumber = Inf;
end

disp("=== JACOBIAN SINGULAR VALUE ANALYSIS ===");

disp(singularValues);

fprintf("Jacobian rank: %d\n",jacobianRank);
fprintf("Nullity: %d\n",nullity);
fprintf("Condition number: %.6f\n",conditionNumber);

singularTable = table( ...
    (1:numel(singularValues))', ...
    singularValues, ...
    VariableNames=["Index","SingularValue"]);

%% 8. Joint sensitivity

Jv = JDirect(4:6,:);
Jw = JDirect(1:3,:);

linearSensitivity = vecnorm(Jv,2,1)';
angularSensitivity = vecnorm(Jw,2,1)';

jointNames = ["J1";"J2";"J3";"J4";"J5";"J6";"J7"];

sensitivityTable = table( ...
    jointNames, ...
    Jv(1,:)', ...
    Jv(2,:)', ...
    Jv(3,:)', ...
    linearSensitivity, ...
    angularSensitivity, ...
    VariableNames=[ ...
    "Joint","TCP_Vx","TCP_Vy","TCP_Vz", ...
    "LinearSensitivity","AngularSensitivity"]);

disp("=== TCP JOINT SENSITIVITY ===");
disp(sensitivityTable);

%% 9. Validate TCP velocity prediction

% A test joint-velocity vector
qDotTest = [
     0.15
    -0.12
     0.10
     0.08
    -0.10
     0.07
     0.12
];

dt = 1e-4;

% Analytical prediction
twistPredicted = JDirect*qDotTest;

% Symmetric configuration perturbation
qPlus = qArm+(dt/2)*qDotTest;
qMinus = qArm-(dt/2)*qDotTest;

TPlus = forwardKinematicsTCP( ...
    robot,qPlus,T_F_TCP,qGripper);

TMinus = forwardKinematicsTCP( ...
    robot,qMinus,T_F_TCP,qGripper);

% Numerical linear velocity
vNumerical = ...
    (TPlus(1:3,4)-TMinus(1:3,4))/dt;

% Numerical angular velocity
RRelative = TPlus(1:3,1:3)* ...
    TMinus(1:3,1:3)';

omegaNumerical = ...
    rotationLogForVelocity(RRelative)/dt;

twistNumerical = [
    omegaNumerical
    vNumerical
];

velocityError = twistPredicted-twistNumerical;

velocityTable = table( ...
    ["Omega_X";"Omega_Y";"Omega_Z"; ...
     "V_X";"V_Y";"V_Z"], ...
    twistPredicted, ...
    twistNumerical, ...
    velocityError, ...
    VariableNames=[ ...
    "Component","Predicted","Numerical","Error"]);

disp("=== TCP VELOCITY VALIDATION ===");
disp(velocityTable);

fprintf("Velocity prediction error: %.3e\n", ...
    norm(velocityError));

%% 10. Jacobian visualization - actual Panda

fig1 = figure(Color="white", ...
    Position=[100 100 1100 800]);

ax1 = axes(Parent=fig1);

show(robot,qFull, ...
    Parent=ax1, ...
    Visuals="on", ...
    Collisions="off", ...
    Frames="off");

hold(ax1,"on");

pF = T_B_F(1:3,4);

h1 = scatter3(ax1,pF(1),pF(2),pF(3), ...
    100,"k","s","filled");

h2 = scatter3(ax1,pTCP(1),pTCP(2),pTCP(3), ...
    140,[0 0.7 0],"p","filled");

plot3(ax1,[pF(1),pTCP(1)], ...
    [pF(2),pTCP(2)], ...
    [pF(3),pTCP(3)], ...
    "g-",LineWidth=2);

legend(ax1,[h1,h2], ...
    {"Flange","TCP"},Location="best");

title(ax1,"Panda - Flange and Tracking Point");

xlabel(ax1,"X (m)");
ylabel(ax1,"Y (m)");
zlabel(ax1,"Z (m)");

axis(ax1,"equal");
grid(ax1,"on");
view(ax1,135,25);

hold(ax1,"off");

exportgraphics(ax1, ...
    fullfile(figureDir,"P01_TCP_FK.png"), ...
    Resolution=300);

savefig(fig1, ...
    fullfile(figureDir,"P01_TCP_FK.fig"));

%% 11. Visualize TCP sensitivity directions

fig2 = figure(Color="white", ...
    Position=[100 100 1000 800]);

ax2 = axes(Parent=fig2);
hold(ax2,"on");

show(robot,qFull, ...
    Parent=ax2, ...
    Visuals="on", ...
    Collisions="off", ...
    Frames="off");

% Scale arrows for visibility
maxSensitivity = max(linearSensitivity);

arrowScale = 0.12/max(maxSensitivity,eps);

colors = lines(7);

for i = 1:7

    direction = Jv(:,i)*arrowScale;

    quiver3(ax2, ...
        pTCP(1),pTCP(2),pTCP(3), ...
        direction(1), ...
        direction(2), ...
        direction(3),0, ...
        Color=colors(i,:), ...
        LineWidth=2.5, ...
        MaxHeadSize=0.7);

    text(ax2, ...
        pTCP(1)+direction(1), ...
        pTCP(2)+direction(2), ...
        pTCP(3)+direction(3), ...
        sprintf(" J%d",i), ...
        Color=colors(i,:), ...
        FontWeight="bold");
end

scatter3(ax2,pTCP(1),pTCP(2),pTCP(3), ...
    100,"k","filled");

title(ax2,"TCP Linear Sensitivity to Individual Joints");

xlabel(ax2,"X (m)");
ylabel(ax2,"Y (m)");
zlabel(ax2,"Z (m)");

axis(ax2,"equal");
grid(ax2,"on");
view(ax2,135,25);

hold(ax2,"off");

exportgraphics(ax2, ...
    fullfile(figureDir,"P01_TCP_Joint_Sensitivity.png"), ...
    Resolution=300);

savefig(fig2, ...
    fullfile(figureDir,"P01_TCP_Joint_Sensitivity.fig"));

%% 12. Plot linear sensitivity magnitudes

fig3 = figure(Color="white", ...
    Position=[100 100 900 550]);

bar(linearSensitivity);

xticks(1:7);
xticklabels(jointNames);

xlabel("Arm Joint");
ylabel("Linear Sensitivity (m/rad)");

title("TCP Linear Sensitivity by Joint");
grid on;

exportgraphics(fig3, ...
    fullfile(figureDir,"P01_TCP_Sensitivity_Magnitudes.png"), ...
    Resolution=300);

savefig(fig3, ...
    fullfile(figureDir,"P01_TCP_Sensitivity_Magnitudes.fig"));

%% 13. Plot finite difference error

fig4 = figure(Color="white", ...
    Position=[100 100 900 550]);

loglog(errorTable.StepSize_rad, ...
    errorTable.RelativeError, ...
    "-o",LineWidth=1.8);

xlabel("Finite Difference Step Size (rad)");
ylabel("Relative Jacobian Error");

title("TCP Jacobian - Step Size Sensitivity");

grid on;

set(gca,"XDir","reverse");

exportgraphics(fig4, ...
    fullfile(figureDir,"P01_TCP_FD_Validation.png"), ...
    Resolution=300);

savefig(fig4, ...
    fullfile(figureDir,"P01_TCP_FD_Validation.fig"));

%% 14. Save numerical results

jacobianTable = array2table( ...
    JDirect, ...
    VariableNames=cellstr(jointNames));

jacobianTable = addvars( ...
    jacobianTable, ...
    ["Omega_X";"Omega_Y";"Omega_Z"; ...
     "V_X";"V_Y";"V_Z"], ...
    Before=1, ...
    NewVariableNames="Component");

writetable(jacobianTable, ...
    fullfile(dataDir,"P01_TCP_Jacobian.csv"));

writetable(errorTable, ...
    fullfile(dataDir,"P01_TCP_FD_Validation.csv"));

writetable(sensitivityTable, ...
    fullfile(dataDir,"P01_TCP_Joint_Sensitivity.csv"));

writetable(velocityTable, ...
    fullfile(dataDir,"P01_TCP_Velocity_Validation.csv"));

writetable(singularTable, ...
    fullfile(dataDir,"P01_TCP_Singular_Values.csv"));

%% 15. Save complete MATLAB workspace data

save(fullfile(dataDir, ...
    "P01_TCP_Kinematics_Results.mat"), ...
    "robot","qRef","T_F_TCP", ...
    "T_B_F","T_B_TCP","JFlange", ...
    "JShifted","JDirect","Jnum", ...
    "JnumByStep","errorTable", ...
    "sensitivityTable","velocityTable", ...
    "singularValues","jacobianRank", ...
    "nullity","conditionNumber", ...
    "qDotTest","twistPredicted", ...
    "twistNumerical","jac");

%% 16. Final summary

disp("====================================");
disp("STEP 01H - COMPLETED");
disp("====================================");

fprintf("TCP FK position: %.5f %.5f %.5f m\n", ...
    pTCP(1),pTCP(2),pTCP(3));

fprintf("Analytical method difference: %.3e\n", ...
    jac.MethodDifference);

fprintf("Finite difference relative error at h=1e-5: %.3e\n", ...
    errorTable.RelativeError(5));

fprintf("Jacobian rank: %d / 6\n",jacobianRank);

fprintf("Nullity: %d\n",nullity);

disp("All result files saved.");

%% Local function for angular velocity validation

function phi = rotationLogForVelocity(R)

    c = (trace(R)-1)/2;
    c = max(-1,min(1,c));

    theta = acos(c);

    v = [
        R(3,2)-R(2,3)
        R(1,3)-R(3,1)
        R(2,1)-R(1,2)
    ];

    if theta < 1e-8
        phi = 0.5*v;
    else
        phi = theta/(2*sin(theta))*v;
    end

end
