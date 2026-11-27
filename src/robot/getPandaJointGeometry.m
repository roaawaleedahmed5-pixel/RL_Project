
function info = getPandaJointGeometry(robot, q)
% Extract Panda joint axes and joint-frame locations.
% All global quantities are expressed in the robot base frame.

bodyNames = [ ...
    "panda_link1"; "panda_link2"; ...
    "panda_link3"; "panda_link4"; ...
    "panda_link5"; "panda_link6"; ...
    "panda_link7"];

n = 7;

jointNames = strings(n,1);
parentNames = strings(n,1);
axisLocal = zeros(n,3);
axisFromTransform = zeros(n,3);
jointOrigins = zeros(n,3);
jointFrames = zeros(4,4,n);
limits = zeros(n,2);

%% Extract each joint
for k = 1:n

    body = getBody(robot, bodyNames(k));
    joint = body.Joint;

    assert(string(joint.Type) == "revolute", ...
        "Expected a revolute arm joint.");

    jointNames(k) = string(joint.Name);
    parentNames(k) = string(body.Parent.Name);

    axisLocal(k,:) = joint.JointAxis;
    limits(k,:) = joint.PositionLimits;

    % Transform from parent body to robot base
    if string(body.Parent.Name) == string(robot.Base.Name)
        TbaseParent = eye(4);
    else
        TbaseParent = getTransform( ...
            robot, q, body.Parent.Name);
    end

    % Joint frame relative to robot base
    TbaseJoint = TbaseParent * ...
        joint.JointToParentTransform;

    jointFrames(:,:,k) = TbaseJoint;

    jointOrigins(k,:) = TbaseJoint(1:3,4)';

    % Express local joint axis in base coordinates
    axisFromTransform(k,:) = ...
        (TbaseJoint(1:3,1:3) * ...
        joint.JointAxis(:))';
end


%% Independent Jacobian cross-check

J = geometricJacobian(robot, q, "panda_link8");

nArm = 7;

% Verify Jacobian dimensions
assert(size(J,1) == 6, ...
    "Jacobian must have six rows.");

% The model contains seven arm joints and two gripper joints.
if size(J,2) == numel(q)

    armColumns = 1:nArm;

elseif size(J,2) == nArm

    armColumns = 1:nArm;

else

    error("Unexpected Jacobian dimensions: %d x %d", ...
        size(J,1), size(J,2));
end

% Extract the seven arm-joint columns
JArm = J(:,armColumns);

% Angular velocity rows contain the joint axes
axisFromJacobian = JArm(1:3,:)';

% Compare both axis calculations
axisError = vecnorm( ...
    axisFromTransform - axisFromJacobian, 2, 2);

% Check the gripper columns if present
if size(J,2) == 9
    fprintf("Full Jacobian dimensions: %d x %d\n", ...
        size(J,1), size(J,2));

    fprintf("Gripper Jacobian column norm: %.3e\n", ...
        norm(J(:,8:9), "fro"));
end

fprintf("Maximum axis calculation error: %.3e\n", ...
    max(axisError));


%% Return results
info.JointNames = jointNames;
info.BodyNames = bodyNames;
info.ParentNames = parentNames;

info.AxisLocal = axisLocal;
info.AxisBase = axisFromTransform;
info.AxisJacobian = axisFromJacobian;

info.JointOrigins = jointOrigins;
info.JointFrames = jointFrames;
info.Limits = limits;
info.AxisError = axisError;
info.Jacobian = J;

info.ArmJacobian = JArm;
info.Jacobian = J;

end
