
function [JnumNominal, errorTable, JnumByStep] = ...
    validateTCPJacobian(robot, qArm, T_F_TCP, ...
    JReference, qGripper, hValues)
% Validate TCP Jacobian using central finite differences.

    qArm = qArm(:);

    n = 7;
    nSteps = numel(hValues);

    JnumByStep = zeros(6,n,nSteps);

    froError = zeros(nSteps,1);
    relativeError = zeros(nSteps,1);
    maxError = zeros(nSteps,1);
    angularError = zeros(nSteps,1);
    linearError = zeros(nSteps,1);

    %% Calculate numerical Jacobian

    for k = 1:nSteps

        h = hValues(k);

        for i = 1:n

            qPlus = qArm;
            qMinus = qArm;

            qPlus(i) = qPlus(i)+h;
            qMinus(i) = qMinus(i)-h;

            TPlus = forwardKinematicsTCP( ...
                robot,qPlus,T_F_TCP,qGripper);

            TMinus = forwardKinematicsTCP( ...
                robot,qMinus,T_F_TCP,qGripper);

            RPlus = TPlus(1:3,1:3);
            RMinus = TMinus(1:3,1:3);

            pPlus = TPlus(1:3,4);
            pMinus = TMinus(1:3,4);

            %% Linear velocity derivative

            Jv = (pPlus-pMinus)/(2*h);

            %% Angular velocity derivative

            RRelative = RPlus*RMinus';

            angularDisplacement = rotationLogVector( ...
                RRelative);

            Jw = angularDisplacement/(2*h);

            JnumByStep(:,i,k) = [Jw; Jv];

        end

        %% Compare with analytical Jacobian

        Jnum = JnumByStep(:,:,k);

        E = JReference-Jnum;

        froError(k) = norm(E,"fro");

        relativeError(k) = ...
            froError(k)/max(norm(JReference,"fro"),eps);

        maxError(k) = max(abs(E),[],"all");

        angularError(k) = ...
            norm(E(1:3,:),"fro");

        linearError(k) = ...
            norm(E(4:6,:),"fro");

    end

    %% Select nominal step size = 1e-5 rad

    [~,nominalIndex] = min(abs(log10(hValues)-log10(1e-5)));

    JnumNominal = JnumByStep(:,:,nominalIndex);

    %% Results table

    errorTable = table( ...
        hValues(:), ...
        froError, ...
        relativeError, ...
        maxError, ...
        angularError, ...
        linearError, ...
        VariableNames=[ ...
        "StepSize_rad", ...
        "FrobeniusError", ...
        "RelativeError", ...
        "MaximumAbsoluteError", ...
        "AngularError", ...
        "LinearError"]);

end


function phi = rotationLogVector(R)
% Rotation logarithm: SO(3) to rotation vector.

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
