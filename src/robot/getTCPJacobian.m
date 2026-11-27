
function result = getTCPJacobian(robot, qArm, T_F_TCP, qGripper)
% Calculate TCP Jacobian using two independent methods.
%
% Method A: Shift flange Jacobian to TCP.
% Method B: Add a TCP frame to a copied robot model.

    if nargin < 4 || isempty(qGripper)
        qGripper = [0.02; 0.02];
    end

    qArm = qArm(:);
    qGripper = qGripper(:);

    qFull = [qArm; qGripper];

    %% Method A - Flange Jacobian and offset correction

    [T_B_TCP, T_B_F] = forwardKinematicsTCP( ...
        robot, qArm, T_F_TCP, qGripper);

    JFlangeFull = geometricJacobian( ...
        robot, qFull, "panda_link8");

    assert(size(JFlangeFull,1) == 6 && ...
           size(JFlangeFull,2) >= 7, ...
           "Unexpected flange Jacobian dimensions.");

    JFlange = JFlangeFull(:,1:7);

    % TCP offset expressed in base coordinates
    r = T_B_TCP(1:3,4) - T_B_F(1:3,4);

    % Skew-symmetric matrix
    S = [
         0    -r(3)  r(2)
         r(3)  0    -r(1)
        -r(2)  r(1)  0
    ];

    % Preserve angular velocity and shift linear velocity
    JShifted = [
        JFlange(1:3,:)
        JFlange(4:6,:) - S*JFlange(1:3,:)
    ];

    %% Method B - Direct TCP frame Jacobian

    % Copy model to preserve the original robot
    robotTCP = copy(robot);

    % Attach TCP to the flange
    flangeBody = getBody(robotTCP,"panda_link8");

    addFrame(flangeBody, ...
        "panda_tcp", ...
        "panda_link8", ...
        T_F_TCP);

    JDirectFull = geometricJacobian( ...
        robotTCP, qFull, "panda_tcp");

    assert(size(JDirectFull,1) == 6 && ...
           size(JDirectFull,2) >= 7, ...
           "Unexpected TCP Jacobian dimensions.");

    JDirect = JDirectFull(:,1:7);

    %% Return results

    result.T_B_TCP = T_B_TCP;
    result.T_B_F = T_B_F;
    result.OffsetBase = r;

    result.JFlangeFull = JFlangeFull;
    result.JFlange = JFlange;

    result.JShifted = JShifted;

    result.JDirectFull = JDirectFull;
    result.JDirect = JDirect;

    result.GripperColumnNorm = ...
        norm(JDirectFull(:,8:end),"fro");

    result.MethodDifference = ...
        norm(JShifted-JDirect,"fro");

end
