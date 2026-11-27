
function skipPairs = pandaCollisionSkipPairs(robot)
% Collision exclusions for the Franka Panda model.
% Retains standard parent-child exclusions.
% Adds only the verified rigid Link 7 - hand pair.

    link8 = getBody(robot, "panda_link8");
    hand = getBody(robot, "panda_hand");

    assert(strcmp(link8.Joint.Type, "fixed") && ...
           strcmp(hand.Joint.Type, "fixed"), ...
           "Link 7 to hand must be rigidly connected.");

    % Standard parent-child exclusions
    n = robot.NumBodies;
    skipPairs = cell(n+1, 2);

    for k = 1:n
        body = robot.Bodies{k};

        skipPairs(k,:) = { ...
            body.Parent.Name, body.Name};
    end

    % Permanent overlap within the rigid tool assembly
    skipPairs(end,:) = { ...
        "panda_link7", "panda_hand"};
end
