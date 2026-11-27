
%% STEP 02B.4 - VALIDATE RESET DIVERSITY
% Project: Franka Moving-Target Tracking RL
% MATLAB R2025b

clear; clc; close all;

%% 1. Project setup

scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);

addpath(genpath(fullfile(projectRoot,"src")));
addpath(fullfile(projectRoot,"config"));

validationDir = fullfile(projectRoot, ...
    "results","progress2","validation");

figDir = fullfile(projectRoot, ...
    "results","progress2","figures");

if ~isfolder(validationDir), mkdir(validationDir); end
if ~isfolder(figDir), mkdir(figDir); end

fprintf("Project root: %s\n",projectRoot);

%% 2. Load robot and configuration

cfg = frankaTrackingConfig();

N = cfg.reset.validationCount;
distinctTol = cfg.reset.distinctTolerance;

assert(N >= 20, ...
    "At least 20 reset configurations are required.");

assert(cfg.reset.full.speedRange(2) <= 0.01+1e-12, ...
    "Target speed exceeds the project limit.");

assert(norm(cfg.reset.full.direction(:)- ...
    cfg.target.direction(:)) < 1e-12, ...
    "Reset direction differs from the task direction.");

assert(abs(norm(cfg.reset.full.direction)-1) < 1e-12);

robot = loadrobot("frankaEmikaPanda", ...
    DataFormat="column");

robotTCP = copy(robot);

addFrame(getBody(robotTCP,"panda_link8"), ...
    "panda_tcp","panda_link8",cfg.T_F_TCP);

skipPairs = pandaCollisionSkipPairs(robot);

%% 3. Initialize reproducible sampling

randomStream = RandStream("mt19937ar", ...
    "Seed",cfg.reset.sampleSeed);

maxCollectionCalls = 10*N;

resetCalls = 0;
collected = 0;
duplicateAcceptedCount = 0;
totalCandidateAttempts = 0;

aggregateRejections = struct();

qSamples = nan(N,7);
obsSamples = nan(N,cfg.observation.dimension);

tcpStarts = nan(N,3);
targetEnds = nan(N,3);
targetSpeeds = nan(N,1);

sigmaMins = nan(N,1);
conditionNumbers = nan(N,1);
lineClearances = nan(N,1);
lineStepErrors = nan(N,1);
resetAttempts = zeros(N,1);

targetLines = cell(N,1);
resetLogs = cell(N,1);

fprintf("\nCollecting %d distinct valid resets...\n",N);

%% 4. Collect distinct valid configurations

while collected < N && resetCalls < maxCollectionCalls

    resetCalls = resetCalls+1;

    [obs,logs] = resetPandaTrackingEnv( ...
        robot,robotTCP,cfg,"sampled", ...
        randomStream,skipPairs);

    totalCandidateAttempts = ...
        totalCandidateAttempts+logs.resetAttemptCount;

    %% Aggregate rejected candidate reasons

    fields = fieldnames(logs.resetRejectionCounts);

    if isempty(fieldnames(aggregateRejections))

        aggregateRejections = logs.resetRejectionCounts;

    else

        for k = 1:numel(fields)

            f = fields{k};

            aggregateRejections.(f) = ...
                aggregateRejections.(f) + ...
                logs.resetRejectionCounts.(f);

        end
    end

    %% Validate the accepted reset

    v = logs.resetValidation;
    q = logs.q(:);

    assert(v.Valid);
    assert(v.JointLimitsPass);
    assert(~v.SelfCollision);
    assert(isempty(v.CollisionPairs));

    assert(v.TCPInsideWorkspace);
    assert(v.DexterityPass);
    assert(v.TargetLineInsideWorkspace);

    assert(v.TargetSpeedRangePass);
    assert(v.TargetDirectionPass);

    assert(v.SigmaMin >= cfg.reset.full.sigmaMinFloor);
    assert(v.ConditionNumber <= cfg.reset.full.conditionCeiling);

    %% Verify sampling limits

    assert(all(abs(q-cfg.qReady(:)) <= ...
        cfg.reset.full.armHalfRange+1e-12));

    assert(logs.targetSpeed >= ...
        cfg.reset.full.speedRange(1)-1e-12);

    assert(logs.targetSpeed <= ...
        min(cfg.reset.full.speedRange(2),0.01)+1e-12);

    assert(norm(logs.targetDirection- ...
        cfg.target.direction(:)) < 1e-10);

    %% Verify initial tracking state

    assert(numel(obs) == 15);
    assert(all(isfinite(obs)));

    assert(norm(logs.initialTrackingError) < 1e-9);

    assert(norm(logs.targetPosition- ...
        logs.initialTCPPosition) < 1e-12);

    assert(norm(obs(8:10)) < 1e-9);

    assert(norm(obs(11:13)- ...
        logs.targetVelocity/cfg.observation.velocityScale) < 1e-10);

    assert(abs(obs(14)) < 1e-12);
    assert(abs(obs(15)) < 1e-12);

    %% Verify the complete target line

    L = v.TargetLine;

    assert(size(L,1) == cfg.maxSteps+1);
    assert(size(L,2) == 3);

    assert(norm(L(1,:)'-v.TCPPosition) < 1e-10);

    expectedEnd = v.TCPPosition + ...
        cfg.duration*logs.targetVelocity;

    assert(norm(L(end,:)'-expectedEnd) < 1e-9);

    expectedIncrement = ...
        (cfg.dt*logs.targetVelocity(:))';

    actualIncrement = diff(L,1,1);

    lineStepError = max(abs( ...
        actualIncrement-expectedIncrement),[],"all");

    assert(lineStepError < 1e-10, ...
        "Target motion is not constant.");

    directionProgress = ...
        actualIncrement*logs.targetDirection(:);

    assert(all(directionProgress > 0), ...
        "Target direction reversal detected.");

    %% Check that the candidate is genuinely distinct

    isDuplicate = false;

    for j = 1:collected

        if norm(qSamples(j,:)-q',inf) <= distinctTol

            isDuplicate = true;
            break;

        end
    end

    if isDuplicate

        duplicateAcceptedCount = ...
            duplicateAcceptedCount+1;

        continue;

    end

    %% Store the unique configuration

    collected = collected+1;

    qSamples(collected,:) = q';
    obsSamples(collected,:) = obs(:)';

    tcpStarts(collected,:) = v.TCPPosition(:)';
    targetEnds(collected,:) = v.TargetEnd(:)';

    targetSpeeds(collected) = logs.targetSpeed;

    sigmaMins(collected) = v.SigmaMin;
    conditionNumbers(collected) = v.ConditionNumber;

    lineClearances(collected) = ...
        v.TargetLineMinClearance;

    lineStepErrors(collected) = lineStepError;

    resetAttempts(collected) = ...
        logs.resetAttemptCount;

    targetLines{collected} = L;
    resetLogs{collected} = logs;

    fprintf("Accepted unique reset %02d/%02d | ", ...
        collected,N);

    fprintf("TCP=[%.4f %.4f %.4f] | ", ...
        v.TCPPosition);

    fprintf("Speed=%.5f m/s | ",logs.targetSpeed);

    fprintf("sigma_min=%.4f | Attempts=%d\n", ...
        v.SigmaMin,logs.resetAttemptCount);

end

assert(collected == N, ...
    "Could not collect %d unique configurations. Collected %d.", ...
    N,collected);

%% 5. Calculate diversity statistics

minJointDistance = inf;
minTCPDistance = inf;

for i = 1:N

    for j = i+1:N

        minJointDistance = min(minJointDistance, ...
            norm(qSamples(i,:)-qSamples(j,:)));

        minTCPDistance = min(minTCPDistance, ...
            norm(tcpStarts(i,:)-tcpStarts(j,:)));

    end
end

targetLengths = vecnorm(targetEnds-tcpStarts,2,2);

totalRejected = totalCandidateAttempts-resetCalls;

rejectionFields = fieldnames(aggregateRejections);
rejectionValues = zeros(numel(rejectionFields),1);

for k = 1:numel(rejectionFields)

    rejectionValues(k) = ...
        aggregateRejections.(rejectionFields{k});

end

assert(sum(rejectionValues) == totalRejected, ...
    "Rejection accounting does not match candidate attempts.");

acceptanceRate = resetCalls/totalCandidateAttempts;

uniqueYield = N/totalCandidateAttempts;

%% 6. Construct reset configuration table

resetID = (1:N)';

resetTable = table( ...
    resetID,resetAttempts,targetSpeeds, ...
    repmat(cfg.target.direction(1),N,1), ...
    repmat(cfg.target.direction(2),N,1), ...
    repmat(cfg.target.direction(3),N,1), ...
    tcpStarts(:,1),tcpStarts(:,2),tcpStarts(:,3), ...
    targetEnds(:,1),targetEnds(:,2),targetEnds(:,3), ...
    targetLengths,lineClearances, ...
    sigmaMins,conditionNumbers, ...
    qSamples(:,1),qSamples(:,2),qSamples(:,3), ...
    qSamples(:,4),qSamples(:,5),qSamples(:,6), ...
    qSamples(:,7), ...
    VariableNames=[ ...
    "ResetID","ResetAttempts","TargetSpeed_mps", ...
    "DirectionX","DirectionY","DirectionZ", ...
    "TCPStartX_m","TCPStartY_m","TCPStartZ_m", ...
    "TargetEndX_m","TargetEndY_m","TargetEndZ_m", ...
    "TargetLineLength_m","MinLineClearance_m", ...
    "SigmaMin_m_per_rad","ConditionNumber", ...
    "J1_rad","J2_rad","J3_rad","J4_rad", ...
    "J5_rad","J6_rad","J7_rad"]);

rejectionNames = string(rejectionFields);

rejectionSummary = table( ...
    rejectionNames,rejectionValues, ...
    VariableNames=["RejectionReason","Count"]);

%% 7. Construct complete target-line dataset

steps = (0:cfg.maxSteps)';

nPerLine = cfg.maxSteps+1;

allTargetLines = vertcat(targetLines{:});

targetLineTable = table( ...
    repelem((1:N)',nPerLine), ...
    repmat(steps,N,1), ...
    repmat(steps*cfg.dt,N,1), ...
    allTargetLines(:,1), ...
    allTargetLines(:,2), ...
    allTargetLines(:,3), ...
    VariableNames=["ResetID","Step","Time_s", ...
    "TargetX_m","TargetY_m","TargetZ_m"]);

%% 8. Summary table

summaryTable = table( ...
    N,resetCalls,totalCandidateAttempts,totalRejected, ...
    duplicateAcceptedCount, ...
    100*acceptanceRate,100*uniqueYield, ...
    minJointDistance,minTCPDistance, ...
    min(targetSpeeds),max(targetSpeeds), ...
    min(targetLengths),max(targetLengths), ...
    min(sigmaMins),max(conditionNumbers), ...
    min(lineClearances),max(lineStepErrors), ...
    VariableNames=[ ...
    "UniqueResets","ResetCalls","CandidateAttempts", ...
    "RejectedCandidates","DuplicateAccepted", ...
    "AcceptanceRate_pct","UniqueYield_pct", ...
    "MinJointSeparation_rad","MinTCPSeparation_m", ...
    "MinSpeed_mps","MaxSpeed_mps", ...
    "MinTargetLength_m","MaxTargetLength_m", ...
    "MinSigmaMin","MaxConditionNumber", ...
    "MinLineClearance_m","MaxLineStepError_m"]);

%% 9. Save numerical evidence

writetable(resetTable,fullfile(validationDir, ...
    "P02B4_Valid_Reset_Configurations.csv"));

writetable(rejectionSummary,fullfile(validationDir, ...
    "P02B4_Reset_Rejection_Summary.csv"));

writetable(targetLineTable,fullfile(validationDir, ...
    "P02B4_Target_Lines.csv"));

writetable(summaryTable,fullfile(validationDir, ...
    "P02B4_Reset_Diversity_Summary.csv"));

save(fullfile(validationDir, ...
    "P02B4_Reset_Diversity.mat"), ...
    "cfg","resetTable","rejectionSummary", ...
    "targetLineTable","summaryTable", ...
    "qSamples","obsSamples","tcpStarts", ...
    "targetEnds","targetSpeeds","targetLines", ...
    "resetLogs","aggregateRejections", ...
    "totalCandidateAttempts","resetCalls", ...
    "duplicateAcceptedCount","minJointDistance", ...
    "minTCPDistance","-v7.3");

%% 10. Save readable summary

fid = fopen(fullfile(validationDir, ...
    "P02B4_Reset_Diversity_Summary.txt"),"w");

assert(fid > 0);

fprintf(fid,"STEP 02B.4 - RESET DIVERSITY VALIDATION\n");
fprintf(fid,"========================================\n\n");

fprintf(fid,"Status: PASS\n");
fprintf(fid,"Unique valid configurations: %d\n",N);
fprintf(fid,"Sampling seed: %d\n",cfg.reset.sampleSeed);

fprintf(fid,"Reset calls: %d\n",resetCalls);
fprintf(fid,"Candidate attempts: %d\n",totalCandidateAttempts);
fprintf(fid,"Rejected candidates: %d\n",totalRejected);
fprintf(fid,"Duplicate accepted configurations skipped: %d\n", ...
    duplicateAcceptedCount);

fprintf(fid,"Candidate acceptance rate: %.2f %%\n", ...
    100*acceptanceRate);

fprintf(fid,"Unique reset yield: %.2f %%\n\n", ...
    100*uniqueYield);

fprintf(fid,"Target direction: [%.6f %.6f %.6f]\n", ...
    cfg.target.direction);

fprintf(fid,"Target speed range: %.5f - %.5f m/s\n", ...
    min(targetSpeeds),max(targetSpeeds));

fprintf(fid,"Target direction fixed across episodes: YES\n");
fprintf(fid,"Target speed constant within each episode: YES\n");
fprintf(fid,"Direction reversal: NONE\n");
fprintf(fid,"Target-line workspace validation: PASS\n\n");

fprintf(fid,"Minimum pairwise joint separation: %.8f rad\n", ...
    minJointDistance);

fprintf(fid,"Minimum pairwise TCP separation: %.8f m\n", ...
    minTCPDistance);

fprintf(fid,"Minimum singular value: %.6f\n",min(sigmaMins));

fprintf(fid,"Maximum condition number: %.6f\n", ...
    max(conditionNumbers));

fprintf(fid,"Minimum target-line clearance: %.6f m\n", ...
    min(lineClearances));

fprintf(fid,"\nREJECTION BREAKDOWN\n");

for k = 1:numel(rejectionFields)

    fprintf(fid,"%s: %d\n", ...
        rejectionFields{k},rejectionValues(k));

end

fprintf(fid,"\nAll 20 initial configurations passed:\n");
fprintf(fid,"Joint limits: PASS\n");
fprintf(fid,"Self-collision: PASS\n");
fprintf(fid,"TCP workspace: PASS\n");
fprintf(fid,"Dexterity: PASS\n");
fprintf(fid,"Target-line containment: PASS\n");
fprintf(fid,"15D observation: PASS\n");
fprintf(fid,"Initial tracking error: PASS\n");

fprintf(fid,"\nThis validation establishes reset validity and diversity.\n");
fprintf(fid,"It does not establish successful robot tracking.\n");

fclose(fid);

%% 11. Visualize workspace distribution

fig1 = figure( ...
    Color="white", ...
    Position=[100 80 1250 900]);

ax = axes(Parent=fig1);
hold(ax,"on");

drawWorkspaceBox(ax,cfg.box);

for k = 1:N

    L = targetLines{k};

    plot3(ax,L(:,1),L(:,2),L(:,3), ...
        "-",Color=[0.72 0.72 0.72], ...
        LineWidth=1.0,HandleVisibility="off");

end

hStart = scatter3(ax, ...
    tcpStarts(:,1),tcpStarts(:,2),tcpStarts(:,3), ...
    65,targetSpeeds,"filled");

hStart.DisplayName = "TCP reset positions";

hEnd = scatter3(ax, ...
    targetEnds(:,1),targetEnds(:,2),targetEnds(:,3), ...
    35,[0.2 0.2 0.2],"^","filled");

hEnd.DisplayName = "Target endpoints";

TReady = forwardKinematicsTCP( ...
    robot,cfg.qReady,cfg.T_F_TCP, ...
    cfg.fingerPositionEach*ones(2,1));

pReady = TReady(1:3,4);

hReady = scatter3(ax, ...
    pReady(1),pReady(2),pReady(3), ...
    140,"k","*");

hReady.DisplayName = "qReady TCP";

axis(ax,"equal");
grid(ax,"on");
box(ax,"on");

xlim(ax,cfg.box(1,:));
ylim(ax,cfg.box(2,:));
zlim(ax,cfg.box(3,:));

xlabel(ax,"X (m)");
ylabel(ax,"Y (m)");
zlabel(ax,"Z (m)");

title(ax,"20 Valid Reset Configurations and Target Lines");

view(ax,135,25);

colormap(ax,turbo(256));

cb = colorbar(ax);
cb.Label.String = "Target speed (m/s)";

legend(ax,[hStart,hEnd,hReady],Location="best");

hold(ax,"off");

saveFigure(fig1,figDir, ...
    "P02B4_Reset_Workspace_Distribution");

%% 12. Visualize joint-space and speed diversity

fig2 = figure( ...
    Color="white", ...
    Position=[100 100 1350 650]);

tl = tiledlayout(fig2,1,2, ...
    Padding="compact", ...
    TileSpacing="compact");

%% Joint-space deviations

ax1 = nexttile(tl,1);

jointDeviationDeg = ...
    (qSamples-cfg.qReady(:)')*180/pi;

imagesc(ax1,1:7,1:N,jointDeviationDeg);

set(ax1,"YDir","normal");

xticks(ax1,1:7);
xticklabels(ax1,compose("J%d",1:7));

xlabel(ax1,"Arm joint");
ylabel(ax1,"Reset configuration");

title(ax1,"Joint Deviations from qReady");

cb1 = colorbar(ax1);
cb1.Label.String = "Joint deviation (degrees)";

grid(ax1,"on");

%% Target speed distribution

ax2 = nexttile(tl,2);

plot(ax2,1:N,1000*targetSpeeds, ...
    "o-",LineWidth=1.6);

hold(ax2,"on");

yline(ax2,1000*cfg.reset.full.speedRange(1), ...
    "--",Color=[0.8 0.2 0.2], ...
    DisplayName="Minimum configured speed");

yline(ax2,1000*cfg.reset.full.speedRange(2), ...
    "--",Color=[0.2 0.3 0.8], ...
    DisplayName="Maximum configured speed");

xlabel(ax2,"Reset configuration");
ylabel(ax2,"Target speed (mm/s)");

title(ax2,"Sampled Target Speeds");

grid(ax2,"on");
legend(ax2,Location="best");

hold(ax2,"off");

title(tl,"Reset Diversity Analysis");

saveFigure(fig2,figDir, ...
    "P02B4_Reset_Joint_and_Speed_Diversity");

%% 13. Final summary

fprintf("\n========================================\n");
fprintf("STEP 02B.4 - RESET DIVERSITY PASSED\n");
fprintf("========================================\n");

fprintf("Unique valid resets: %d\n",N);

fprintf("Candidate attempts: %d\n", ...
    totalCandidateAttempts);

fprintf("Rejected candidates: %d\n",totalRejected);

fprintf("Duplicate accepted configurations: %d\n", ...
    duplicateAcceptedCount);

fprintf("Minimum joint separation: %.6f rad\n", ...
    minJointDistance);

fprintf("Minimum TCP separation: %.6f m\n", ...
    minTCPDistance);

fprintf("Target speed range: %.5f - %.5f m/s\n", ...
    min(targetSpeeds),max(targetSpeeds));

fprintf("Minimum sigma: %.5f\n",min(sigmaMins));

fprintf("Maximum condition number: %.5f\n", ...
    max(conditionNumbers));

fprintf("\nResults and figures saved successfully.\n");

%% LOCAL FUNCTIONS

function drawWorkspaceBox(ax,box)

    xL = box(1,1); xU = box(1,2);
    yL = box(2,1); yU = box(2,2);
    zL = box(3,1); zU = box(3,2);

    vertices = [ ...
        xL yL zL;
        xU yL zL;
        xU yU zL;
        xL yU zL;
        xL yL zU;
        xU yL zU;
        xU yU zU;
        xL yU zU];

    edges = [ ...
        1 2; 2 3; 3 4; 4 1;
        5 6; 6 7; 7 8; 8 5;
        1 5; 2 6; 3 7; 4 8];

    for k = 1:size(edges,1)

        p1 = vertices(edges(k,1),:);
        p2 = vertices(edges(k,2),:);

        plot3(ax,[p1(1) p2(1)], ...
            [p1(2) p2(2)], ...
            [p1(3) p2(3)], ...
            "k--",LineWidth=1.1, ...
            HandleVisibility="off");

    end
end

function saveFigure(fig,folder,stem)

    axesHandles = findall(fig,"Type","axes");

    for k = 1:numel(axesHandles)

        try
            axesHandles(k).Toolbar.Visible = "off";
        catch
        end

    end

    drawnow;

    exportgraphics(fig, ...
        fullfile(folder,stem+".png"), ...
        Resolution=300);

    savefig(fig,fullfile(folder,stem+".fig"));

end
