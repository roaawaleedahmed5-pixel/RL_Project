
function [pairs, isColliding] = listSelfCollisionPairs(robot, q, skipPairs)
% Return colliding body pairs using the specified exclusion rules.

    if nargin < 3
        skipPairs = "parent";
    end

    [isColliding, separation] = checkCollision( ...
        robot, q, ...
        Exhaustive="on", ...
        SkippedSelfCollisions=skipPairs);

    names = string([robot.BodyNames, {robot.Base.Name}]);

    [i, j] = find(triu(isnan(separation), 1));

    bodyA = reshape(names(i), [], 1);
    bodyB = reshape(names(j), [], 1);

    pairs = table(bodyA, bodyB, ...
        VariableNames=["BodyA", "BodyB"]);
end
