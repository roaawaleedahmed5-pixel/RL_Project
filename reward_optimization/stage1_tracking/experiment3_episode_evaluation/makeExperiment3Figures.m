function makeExperiment3Figures(E,M,R,X,S,C,K,opt,cfg,folder)
panda = E(string({E.Level})=="Panda");
colors = [0.16 .23 .31; .02 .45 .67; .79 .32 .15; .16 .56 .39; .46 .33 .67; .5 .44 .19];
models = ["R0","R1","R2"];
tol = 1000*cfg.posTol;
finalStart = (cfg.maxSteps-cfg.finalAssessmentSteps)*cfg.dt;
terminalT = cfg.maxSteps*cfg.dt;
w = opt.displayWeight;

fig = newFigure("Panda episode histories",720);
L = tiledlayout(fig,2,3,"TileSpacing","compact");
scenarios = {["accurate","hold5","hold10","hold15","hold19"], ...
    ["stationary6","stationary8","stationary10","hold60","parallel60","partial"], ...
    ["fast","gradual","large_recovery","late_recovery","failed_recovery"], ...
    ["hold5","osc_inside","osc_cross","overshoot"], ...
    ["hold15","poor_early_success","excellent_late_loss","brief_violation","sustained_violation"]};
headings = ["A  Accurate and acceptable","B  Sustained poor tracking","C  Loss and recovery", ...
    "D  Oscillation and overshoot","E  Final-window outcomes"];
for group = 1:numel(scenarios)
    nexttile; hold on
    for j = 1:numel(scenarios{group})
        id = scenarios{group}(j);
        logged = panda(string({panda.ID})==id);
        if ~isempty(logged)
            time = cfg.dt*(0:numel(logged.Error)-1)';
            plot(time,1000*logged.Error,"Color",colors(j,:),"LineWidth",1.3, ...
                "DisplayName",label(id));
        end
    end
    yline(tol,":","20 mm","HandleVisibility","off","LabelHorizontalAlignment","left");
    xline(finalStart,"--","15 s","HandleVisibility","off");
    xlabel("Time (s)"); ylabel("TCP error (mm)"); title(headings(group)); grid on
    legend("Location","best","FontSize",8);
end
title(L,"Measured tracking and the start of final assessment");
savePair(fig,folder,"01_episode_tracking");

fig = newFigure("Reward components by transition",760);
L = tiledlayout(fig,3,2,"TileSpacing","compact");
componentIDs = ["stationary10","hold60","fast"];
for k = 1:numel(componentIDs)
    x = findData(X,M,componentIDs(k));
    P = x.Components;
    t = x.Steps*cfg.dt;
    nexttile; hold on
    h = plot(t,P{:,["IncludedTracking","IncludedTolerance","IncludedMovement"]},"LineWidth",1.35);
    for j = 1:3
        h(j).Color = colors(j,:);
    end
    yline(0,":","HandleVisibility","off");
    xline(finalStart,"--","HandleVisibility","off");
    ylabel("R0 components"); xlabel("Time (s)");
    title(label(componentIDs(k))+" | terminal "+compose("%+g",P.IncludedTerminal(end))+" at 20 s");
    if k==1
        legend(["Exponential","Tolerance bonus","Movement penalty"],"Location","best","FontSize",9);
    end
    grid on
    nexttile; hold on
    plot(t,P.IncludedProgressPerWeight*w,"Color",colors(2,:),"LineWidth",1.35);
    plot(t,P.IncludedOutsidePerWeight*w,"Color",colors(3,:),"LineWidth",1.35);
    yline(0,":","HandleVisibility","off");
    xline(finalStart,"--","HandleVisibility","off");
    ylabel("Candidate contribution"); xlabel("Time (s)");
    title("R1 and R2 additions at weight "+string(w));
    if k==1
        legend(["R1 progress","R2 outside penalty"],"Location","best","FontSize",9);
    end
    grid on
end
title(L,"Included per-transition components, with separate candidate additions");
savePair(fig,folder,"02_reward_components");

fig = newFigure("Cumulative episode return",480);
L = tiledlayout(fig,1,3,"TileSpacing","compact");
for id = ["accurate","stationary10","fast"]
    x = findData(X,M,id);
    select = x.Variants=="R0" | x.Weights==w;
    t = cfg.dt*[0;x.Steps];
    y = [zeros(1,3);cumsum(x.Rewards(:,select),1)];
    nexttile; hold on
    styles = ["-","--","-."];
    for j = 1:3
        plot(t,y(:,j),styles(j),"Color",colors(j,:),"LineWidth",1.5, ...
            "DisplayName",models(j));
        plot(t(end),y(end,j),".","Color",colors(j,:),"HandleVisibility","off");
    end
    xline(terminalT,":","Terminal","HandleVisibility","off","LabelHorizontalAlignment","left");
    xlim([0 terminalT+.25]); xlabel("Time (s)"); ylabel("Cumulative reward");
    title(label(id)); legend("Location","best"); grid on
end
title(L,"Cumulative undiscounted rewards at candidate weight "+string(w));
savePair(fig,folder,"03_cumulative_return");

fig = newFigure("Episode return and desired rankings",690);
L = tiledlayout(fig,2,3,"TileSpacing","compact");
groups = ["A","B","C","D","E"];
ordinary = R.Level=="Panda" & ismember(R.Group,groups) & R.Gamma==opt.primaryGamma & ...
    (R.Variant=="R0" | ismember(R.Weight,opt.promising));
range = [min(R.Return(ordinary)) max(R.Return(ordinary))];
padding = .05*diff(range);
for j = 1:3
    nexttile; hold on
    model = models(j);
    weights = opt.promising;
    if model=="R0"
        weights = 0;
    end
    for q = 1:numel(weights)
        r = R(R.Level=="Panda" & ismember(R.Group,groups) & R.Gamma==opt.primaryGamma & ...
            R.Variant==model & R.Weight==weights(q),:);
        [~,g] = ismember(r.Group,groups);
        offset = (q-(numel(weights)+1)/2)*.15;
        x = g+offset;
        scatter(x(r.Success),r.Return(r.Success),16,colors(4,:),"filled", ...
            "MarkerFaceAlpha",.45,"HandleVisibility","off");
        scatter(x(~r.Success),r.Return(~r.Success),22,colors(3,:),"x","HandleVisibility","off");
    end
    scatter(nan,nan,18,colors(4,:),"filled","DisplayName","Task success");
    scatter(nan,nan,22,colors(3,:),"x","DisplayName","Tracking failure");
    xticks(1:5); xticklabels(groups); xlim([.5 5.5]);
    ylim(range+[-padding padding]);
    title(model); ylabel("Episode return"); xlabel("Scenario group");
    if j==1
        legend("Location","best");
    end
    grid on
end
for j = 1:3
    nexttile; hold on
    Z = K(K.Level=="Panda" & ismember(K.Comparison,["all_task","all_engineering"]) & ...
        K.Gamma==opt.primaryGamma & K.Variant==models(j) & (K.Weight==0 | ...
        ismember(K.Weight,opt.promising)),:);
    for i = 1:2
        kind = ["all_task","all_engineering"];
        S1 = Z(Z.Comparison==kind(i),:);
        plot(S1.Weight,S1.MinimumMargin,"-o","Color",colors(i+2,:), ...
            "DisplayName",replace(kind(i),"all_",""));
    end
    yline(0,"k:","HandleVisibility","off");
    xlabel("Candidate weight"); ylabel("Worst desired margin");
    xlim([-.001 .026]); xticks([0 opt.promising]); xtickangle(35);
    if j==1
        legend("Location","best");
    end
    title(models(j)+" | negative margins are violations"); grid on
end
title(L,"Panda episode returns at gamma "+string(opt.primaryGamma)+ ...
    " | candidate weights 0.010, 0.015, 0.020, 0.025 left to right within each group");
savePair(fig,folder,"04_episode_rankings");

fig = newFigure("Weight and discount sensitivity",690);
L = tiledlayout(fig,2,2,"TileSpacing","compact");
for model = ["R1","R2"]
    nexttile; hold on
    styles = ["-o","--s","-.^",":d"];
    for i = 1:numel(opt.gammas)
        g = opt.gammas(i);
        h = K(K.Level=="Panda" & K.Comparison=="all_task" & K.Variant==model & K.Gamma==g,:);
        plot(h.Weight,h.SatisfiedPct,styles(i),"Color",colors(i,:),"LineWidth",1.35, ...
            "DisplayName","gamma "+string(g));
    end
    ylim([0 105]); xlabel("Candidate weight"); ylabel("Task-priority pairs satisfied (%)");
    title(model); legend("Location","best"); grid on
end
nexttile; hold on
for j = 2:3
    for g = [opt.primaryGamma 1]
        h = K(K.Level=="Panda" & K.Comparison=="final_window_priority" & ...
            K.Variant==models(j) & K.Gamma==g,:);
        style = "-o";
        if g==1
            style = "--s";
        end
        plot(h.Weight,h.MinimumMargin,style,"Color",colors(j,:),"LineWidth",1.35, ...
            "DisplayName",models(j)+" gamma "+string(g));
    end
end
yline(0,"k:","HandleVisibility","off");
title("Worst final-window-priority margin"); xlabel("Candidate weight"); ylabel("Preferred minus other");
legend("Location","best","FontSize",8); grid on
nexttile; hold on
h = C(C.Variant=="R1",:);
other = C(C.Variant=="R2",:);
assert(isequal(h{:,3:6},other{:,3:6}));
plot(h.Weight,h.AllPct,"-o","Color",colors(1,:),"LineWidth",1.4,"DisplayName","All corrections");
plot(h.Weight,h.SmallPct,"-^","Color",colors(2,:),"DisplayName","Small");
plot(h.Weight,h.MediumPct,"-s","Color",colors(4,:),"DisplayName","Medium");
plot(h.Weight,h.LargePct,"-d","Color",colors(3,:),"DisplayName","Large");
title("Experiment 2 immediate coverage, both candidates");
xlabel("Candidate weight"); ylabel("Corrections preferred (%)"); ylim([70 103]);
legend("Location","best","FontSize",8); grid on
title(L,"Discount sensitivity and measured corrective-action coverage");
savePair(fig,folder,"05_weight_discount");

fig = newFigure("Matched safety and recovery branches",710);
L = tiledlayout(fig,2,3,"TileSpacing","compact");
var = ["R0","R1","R2"];
weight = [0 w w];
for j = 1:3
    nexttile; hold on
    h = S(S.DecisionStep>0 & S.Variant==var(j) & S.Weight==weight(j) & ...
        S.Gamma==opt.primaryGamma,:);
    plot(h.DecisionStep,h.SafeContinuation,"-o","Color",colors(1,:), ...
        "LineWidth",1.5,"DisplayName","Safe continuation");
    plot(h.DecisionStep,h.SafeRecovery,"-s","Color",colors(4,:), ...
        "LineWidth",1.5,"DisplayName","Safe recovery");
    plot(h.DecisionStep,h.BoundedFailure,"-d","Color",colors(3,:), ...
        "LineWidth",1.5,"DisplayName","Genuine bounded failure");
    xlabel("Executed steps before branch"); ylabel("Discounted remaining return");
    xticks(h.DecisionStep); title(var(j)+" | weight "+string(weight(j)));
    if j==1
        legend("Location","best","FontSize",8);
    end
    grid on
end
for g = [opt.primaryGamma 1]
    nexttile; hold on
    for k = unique(S.DecisionStep(S.BoundedStatus=="genuine_bounded"))'
        h = S(S.DecisionStep==k & S.Variant=="R2" & S.Gamma==g,:);
        plot(h.Weight,h.BoundedMinusContinuation,"-o","LineWidth",1.3, ...
            "DisplayName","Decision "+string(k));
    end
    yline(0,"k:","HandleVisibility","off");
    xlabel("R2 weight"); ylabel("Bounded failure minus safe continuation");
    title("Genuine failure | gamma "+string(g));
    legend("Location","best","FontSize",8); grid on
end
nexttile; hold on
for k = unique(S.DecisionStep)'
    h = S(S.DecisionStep==k & S.Variant=="R2" & S.Gamma==opt.primaryGamma,:);
    plot(h.Weight,h.InvalidMinusContinuation,"-o","LineWidth",1.3, ...
        "DisplayName","Decision "+string(k));
end
yline(0,"k:","HandleVisibility","off");
xlabel("R2 weight"); ylabel("Invalid action minus safe continuation");
title("Invalid-action diagnostic | gamma "+string(opt.primaryGamma));
legend("Location","best","FontSize",8); grid on
title(L,"Remaining return from the shared decision");
savePair(fig,folder,"06_early_termination");
end

function result = label(id)
result = replace(id,"_"," ");
end

function x = findData(X,M,id)
x = X(string({X.ID})==id & strcmp(M.Level,"Panda")');
assert(isscalar(x),"Required figure scenario did not complete: %s",id);
end

function f = newFigure(name,height)
f = figure("Name",name,"Visible","on","Color","white","Position",[55 80 1350 height]);
end

function savePair(fig,folder,name)
drawnow;
exportgraphics(fig,fullfile(folder,name+".png"),"Resolution",160);
savefig(fig,fullfile(folder,name+".fig"));
end
