
function [T_B_TCP, T_B_F, qFull] = ...
    forwardKinematicsTCP(robot, qArm, T_F_TCP, qGripper)
% Calculate the Panda TCP pose from seven arm joint angles.

    if nargin < 4 || isempty(qGripper)
        qGripper = [0.02; 0.02];
    end

    qArm = qArm(:);
    qGripper = qGripper(:);

    assert(numel(qArm) == 7, ...
        "The arm must have seven joint angles.");

    assert(numel(qGripper) == 2, ...
        "The gripper must have two joint positions.");

    assert(isequal(size(T_F_TCP), [4 4]), ...
        "TCP transform must be 4x4.");

    % Full Panda configuration
    qFull = [qArm; qGripper];

    % Base to flange transformation
    T_B_F = getTransform(robot, qFull, "panda_link8");

    % Base to manufacturer-defined TCP
    T_B_TCP = T_B_F * T_F_TCP;

end
