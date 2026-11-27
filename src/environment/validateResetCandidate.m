
function report = validateResetCandidate(robot, robotTCP, qArm, ...
    targetSpeed, targetDirection, cfg, skipPairs)
%VALIDATERESETCANDIDATE Validate one proposed Panda reset.
%
% Checks:
% 1. Valid numerical inputs and target settings.
% 2. Seven arm joint limits.
% 3. Self-collision.
% 4. TCP workspace membership.
% 5. Position Jacobian dexterity.
% 6. Complete target-line workspace membership.
%
% This function rejects invalid configurations. It never repairs them.

    if nargin < 7 || isempty(skipPairs)
        skipPairs = pandaCollisionSkipPairs(robot);
    end

    qArm = qArm(:);
    targetDirection = targetDirection(:);

    %% Initialize the diagnostic report

    report = struct();

    report.Valid = false;
    report.Reason = "not_evaluated";

    report.QArm = qArm;
    report.QFull = [qArm; ...
        cfg.fingerPositionEach*ones(2,1)];

    report.TargetSpeed = targetSpeed;
    report.TargetDirection = targetDirection;

    report.TargetSpeedRangePass = false;
    report.TargetDirectionPass = false;

    report.JointLimitsPass = false;
    report.SelfCollision = false;
    report.CollisionPairs = table();

    report.TCPPosition = nan(3,1);
    report.TCPInsideWorkspace = false;

    report.JPosition = nan(3,7);
    report.SingularValues = nan(3,1);
    report.SigmaMin = NaN;
    report.ConditionNumber = Inf;
    report.DexterityPass = false;

    report.TargetLine = nan(cfg.maxSteps+1,3);
    report.TargetEnd = nan(3,1);
    report.TargetLineInsideWorkspace = false;
    report.TargetLineMinClearance = NaN;

    %% 1. Validate numerical inputs

    if numel(qArm) ~= 7 || ...
       numel(targetDirection) ~= 3 || ...
       ~isscalar(targetSpeed) || ...
       ~isreal(qArm) || ~isreal(targetDirection) || ...
       ~isreal(targetSpeed) || ...
       ~all(isfinite(qArm)) || ...
       ~all(isfinite(targetDirection)) || ...
       ~isfinite(targetSpeed) || ...
       targetSpeed <= 0

        report.Reason = "invalid_numeric";
        return;
    end

    if abs(norm(targetDirection)-1) > 1e-8
        report.Reason = "invalid_direction";
        return;
    end

    %% 2. Validate target speed and direction

    speedRange = cfg.reset.full.speedRange(:);

    report.TargetSpeedRangePass = ...
        targetSpeed >= speedRange(1)-1e-12 && ...
        targetSpeed <= speedRange(2)+1e-12;

    if ~report.TargetSpeedRangePass
        report.Reason = "target_speed_range";
        return;
    end

    expectedDirection = cfg.reset.full.direction(:);

    report.TargetDirectionPass = ...
        norm(targetDirection-expectedDirection) <= 1e-8;

    if ~report.TargetDirectionPass
        report.Reason = "target_direction";
        return;
    end

    %% 3. Check the seven physical joint limits

    lower = zeros(7,1);
    upper = zeros(7,1);

    for j = 1:7

        body = getBody(robot, ...
            "panda_link" + string(j));

        joint = body.Joint;

        assert(string(joint.Type) == "revolute", ...
            "Expected a revolute Panda arm joint.");

        limits = joint.PositionLimits;

        lower(j) = limits(1);
        upper(j) = limits(2);

    end

    report.JointLimitsPass = all( ...
        qArm >= lower-1e-12 & ...
        qArm <= upper+1e-12);

    if ~report.JointLimitsPass
        report.Reason = "joint_limits";
        return;
    end

    %% 4. Check self-collision

    [collisionPairs, isColliding] = ...
        listSelfCollisionPairs(robot, ...
        report.QFull, skipPairs);

    report.CollisionPairs = collisionPairs;
    report.SelfCollision = any(isColliding(:));

    if report.SelfCollision
        report.Reason = "self_collision";
        return;
    end

    %% 5. Calculate fingertip-center TCP position

    T_B_TCP = forwardKinematicsTCP( ...
        robot, qArm, cfg.T_F_TCP, ...
        cfg.fingerPositionEach*ones(2,1));

    if ~all(isfinite(T_B_TCP(:)))
        report.Reason = "invalid_numeric";
        return;
    end

    report.TCPPosition = T_B_TCP(1:3,4);

    lowerBox = cfg.box(:,1);
    upperBox = cfg.box(:,2);

    report.TCPInsideWorkspace = all( ...
        report.TCPPosition >= lowerBox-1e-12 & ...
        report.TCPPosition <= upperBox+1e-12);

    if ~report.TCPInsideWorkspace
        report.Reason = "tcp_outside_workspace";
        return;
    end

    %% 6. Calculate the TCP position Jacobian

    JFull = geometricJacobian( ...
        robotTCP, report.QFull, "panda_tcp");

    assert(size(JFull,1) == 6 && ...
           size(JFull,2) >= 7, ...
           "Unexpected TCP Jacobian dimensions.");

    % MATLAB geometric Jacobian:
    % Rows 1:3 = angular velocity
    % Rows 4:6 = linear velocity

    report.JPosition = JFull(4:6,1:7);

    singularValues = svd(report.JPosition);

    report.SingularValues = singularValues(:);

    report.SigmaMin = min(singularValues);
    sigmaMax = max(singularValues);

    if ~all(isfinite(singularValues)) || ...
            report.SigmaMin <= 0

        report.Reason = "dexterity";
        return;
    end

    report.ConditionNumber = ...
        sigmaMax/report.SigmaMin;

    %% 7. Apply the dexterity acceptance criteria

    report.DexterityPass = ...
        report.SigmaMin >= cfg.reset.full.sigmaMinFloor && ...
        report.ConditionNumber <= ...
        cfg.reset.full.conditionCeiling;

    if ~report.DexterityPass
        report.Reason = "dexterity";
        return;
    end

    %% 8. Check the complete moving-target line

    targetVelocity = targetSpeed*targetDirection;

    time = (0:cfg.maxSteps)'*cfg.dt;

    targetLine = report.TCPPosition' + ...
        time*targetVelocity';

    report.TargetLine = targetLine;

    report.TargetEnd = targetLine(end,:)';

    lowerRow = cfg.box(:,1)';
    upperRow = cfg.box(:,2)';

    % Every target position must remain inside the box.

    report.TargetLineInsideWorkspace = all( ...
        targetLine >= lowerRow-1e-12 & ...
        targetLine <= upperRow+1e-12, "all");

    % Minimum geometric clearance from the box boundaries.

    clearances = [ ...
        targetLine-lowerRow
        upperRow-targetLine];

    report.TargetLineMinClearance = ...
        min(clearances,[],"all");

    if ~report.TargetLineInsideWorkspace
        report.Reason = "target_line_outside_workspace";
        return;
    end

    %% Candidate accepted

    report.Valid = true;
    report.Reason = "accepted";

end
