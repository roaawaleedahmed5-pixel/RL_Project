%% STEP 01L.1 - EXTENDED EMPIRICAL WORKSPACE COVERAGE
% MATLAB R2025b. Run from any folder. No collision classification is implied.
% Each method has a nested sequence; checkpoint files allow interrupted runs
% to resume without changing the random streams or overwriting Step 01L.
clear; clc; close all;

root = fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(root,"src")));
oldDir = fullfile(root,"results","progress1","data");
dataDir = fullfile(root,"results","progress1","data");
figDir = fullfile(root,"results","progress1","figures");
if ~isfolder(dataDir), mkdir(dataDir); end
if ~isfolder(figDir), mkdir(figDir); end

sampleSizes = [16384 32768 65536 131072];
voxelSizes = [0.025 0.05 0.1];
seeds = [20261116 20261117 20261118 20261119];
methodNames = ["Uniform random" "Scrambled Sobol 1" ...
               "Scrambled Sobol 2" "Scrambled Sobol 3"];
maxN = sampleSizes(end);

ref = load(fullfile(oldDir,"P01_Validated_Reference.mat"),"qRef","validReference");
tcp = load(fullfile(oldDir,"P01i_Position_Jacobian_Analysis.mat"),"T_F_TCP");
old = load(fullfile(oldDir,"P01L_Sampling_Convergence.mat"), ...
    "qRandom","qSpace","positionRandom","positionSpace", ...
    "sigmaRandom","sigmaSpace","manipRandom","manipSpace", ...
    "T_F_TCP","randomSeed","spaceFillingSeed","useSobol");
assert(ref.validReference && numel(ref.qRef)==9);
assert(isequal(size(tcp.T_F_TCP),[4 4]) && ...
    norm(tcp.T_F_TCP-old.T_F_TCP,"fro")<1e-12);
assert(old.randomSeed==seeds(1) && old.spaceFillingSeed==seeds(2) ...
    && old.useSobol);
% Step 01L used the minimum over both saved 16,384-sample position sets.
% Freeze that exact origin for every extension and scramble so the baseline
% occupancy counts remain directly comparable with the validated CSV.
gridOrigin = min([old.positionRandom;old.positionSpace],[],1);
qRefFull = ref.qRef(:); qGripper = qRefFull(8:9);
T_F_TCP = tcp.T_F_TCP;

robot = loadrobot("frankaEmikaPanda",DataFormat="column");
lower = zeros(1,7); upper = zeros(1,7);
for j=1:7
    limits = getBody(robot,"panda_link"+j).Joint.PositionLimits;
    lower(j)=limits(1); upper(j)=limits(2);
end
assert(all(qRefFull(1:7)'>=lower) && all(qRefFull(1:7)'<=upper));
robotTCP = copy(robot);
addFrame(getBody(robotTCP,"panda_link8"),"panda_tcp", ...
    "panda_link8",T_F_TCP);
Tref = getTransform(robotTCP,qRefFull,"panda_tcp");
assert(norm(Tref-forwardKinematicsTCP(robot,qRefFull(1:7), ...
    T_F_TCP,qGripper),"fro")<1e-8);
Jref = geometricJacobian(robotTCP,qRefFull,"panda_tcp");
Jhelper = getTCPJacobian(robot,qRefFull(1:7),T_F_TCP,qGripper);
assert(norm(Jref(:,1:7)-Jhelper.JDirect,"fro")<1e-8);

% Calculate one method at a time to bound memory use. A saved checkpoint
% must match the generated samples exactly before it can be reused.
for m=1:numel(methodNames)
    rng(seeds(m),"twister");
    if m==1
        % MATLAB fills arrays columnwise. A single larger rand call changes
        % the first 16,384 rows, so append blocks of the original shape.
        U=zeros(maxN,7);
        for block=1:maxN/16384
            first=(block-1)*16384+1;
            U(first:first+16383,:)=rand(16384,7);
        end
    else
        sequence=scramble(sobolset(7),"MatousekAffineOwen");
        U=net(sequence,maxN);
    end
    q=lower+(upper-lower).*U;
    q(1,:)=qRefFull(1:7)';
    if m==1
        oldQ=old.qRandom; oldP=old.positionRandom;
        oldS=old.sigmaRandom; oldM=old.manipRandom;
    elseif m==2
        oldQ=old.qSpace; oldP=old.positionSpace;
        oldS=old.sigmaSpace; oldM=old.manipSpace;
    end
    if m<=2
        assert(max(abs(q(1:16384,:)-oldQ),[],"all")<1e-12, ...
            "Step 01L samples cannot be reproduced with the recorded seed.");
    end
    checkpoint=fullfile(dataDir,sprintf("P01L1_Method_%d.mat",m));
    if isfile(checkpoint)
        saved=load(checkpoint,"q","position","sigma","manip", ...
            "completedN","seed","methodName");
        assert(saved.seed==seeds(m) && saved.methodName==methodNames(m));
        assert(isequal(saved.q,q) && ismember(saved.completedN,[0 sampleSizes]));
        position=saved.position; sigma=saved.sigma; manip=saved.manip;
        completedN=saved.completedN;
    else
        position=nan(maxN,3); sigma=nan(maxN,3); manip=nan(maxN,1);
        completedN=0;
    end
    if completedN==0 && m<=2
        position(1:16384,:)=oldP;
        sigma(1:16384,:)=oldS;
        manip(1:16384)=oldM;
        completedN=16384;
        assert(norm(position(1,:)-Tref(1:3,4)')<1e-9);
        saveCheckpoint(checkpoint,q,position,sigma,manip,completedN, ...
            seeds(m),methodNames(m));
    end
    for level=sampleSizes(sampleSizes>completedN)
        fprintf("%s: evaluating %d through %d\n",methodNames(m), ...
            completedN+1,level);
        for i=completedN+1:level
            qFull=[q(i,:)';qGripper];
            T=getTransform(robotTCP,qFull,"panda_tcp");
            J=geometricJacobian(robotTCP,qFull,"panda_tcp");
            position(i,:)=T(1:3,4)';
            s=svd(J(4:6,1:7),"econ");
            sigma(i,:)=s';
            manip(i)=prod(s);
        end
        completedN=level;
        saveCheckpoint(checkpoint,q,position,sigma,manip,completedN, ...
            seeds(m),methodNames(m));
    end
    assert(all(isfinite(position),"all") && all(isfinite(sigma),"all") ...
        && all(isfinite(manip)));
    if m<=2
        assert(max(abs(position(1:16384,:)-oldP),[],"all")<1e-12);
        assert(max(abs(sigma(1:16384,:)-oldS),[],"all")<1e-12);
        assert(max(abs(manip(1:16384)-oldM))<1e-12);
    end
    summary{m}=summarizeMethod(m,methodNames(m),seeds(m), ...
        position,sigma(:,3),manip,sampleSizes,voxelSizes,gridOrigin); %#ok<SAGROW>
end

summaryTable=vertcat(summary{:});
writetable(summaryTable,fullfile(dataDir,"P01L1_Convergence.csv"));
replicateTable=replicateSpread(summaryTable,sampleSizes,voxelSizes);
writetable(replicateTable,fullfile(dataDir,"P01L1_Sobol_Repeatability.csv"));
criteriaTable=assessCoverage(summaryTable,replicateTable, ...
    sampleSizes,voxelSizes);
writetable(criteriaTable,fullfile(dataDir,"P01L1_Coverage_Assessment.csv"));
save(fullfile(dataDir,"P01L1_Analysis.mat"),"summaryTable", ...
    "replicateTable","criteriaTable","sampleSizes","voxelSizes", ...
    "gridOrigin","seeds","methodNames","T_F_TCP","qRefFull", ...
    "lower","upper");

fig=figure(Visible="off",Color="white",Position=[100 100 1200 900]);
t=tiledlayout(fig,2,2,TileSpacing="compact");
for v=1:3
    ax=nexttile(t); hold(ax,"on");
    for m=1:4
        rows=summaryTable(summaryTable.MethodID==m,:);
        plot(ax,rows.N,rows.("OccupiedVoxels_"+v),"-o", ...
            DisplayName=methodNames(m));
    end
    set(ax,XScale="log",XTick=sampleSizes); grid(ax,"on");
    xlabel(ax,"Joint-space samples"); ylabel(ax,"Occupied voxels");
    title(ax,sprintf("%.0f mm grid",voxelSizes(v)*1000));
end
ax=nexttile(t); hold(ax,"on");
for m=1:4
    rows=summaryTable(summaryTable.MethodID==m,:);
    plot(ax,rows.N,rows.SigmaMinMedian,"-o",DisplayName=methodNames(m));
end
set(ax,XScale="log",XTick=sampleSizes); grid(ax,"on");
xlabel(ax,"Joint-space samples"); ylabel(ax,"Median minimum singular value (m/rad)");
legend(ax,Location="best");
title(t,"Extended workspace sampling convergence");
exportgraphics(fig,fullfile(figDir,"P01L1_Convergence.png"),Resolution=200);
savefig(fig,fullfile(figDir,"P01L1_Convergence.fig")); close(fig);

fid=fopen(fullfile(dataDir,"P01L1_Summary.txt"),"w");
assert(fid>0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,"Step 01L.1 empirical workspace coverage; MATLAB R2025b\n");
fprintf(fid,"Joint-space samples per method: %s\n",mat2str(sampleSizes));
fprintf(fid,"Seeds: %s; Sobol scrambling: MatousekAffineOwen\n",mat2str(seeds));
fprintf(fid,"Fixed voxel origin (m): %s\n",mat2str(gridOrigin));
fprintf(fid,"Saved Step 01L first-level data reused and verified for methods 1 and 2.\n");
fprintf(fid,"No collision checks. Occupancy describes sampled kinematic reachability only.\n");
fprintf(fid,"Coverage assessment by voxel size (mm):\n");
for v=1:3
    fprintf(fid,"%.0f: %s\n",1000*voxelSizes(v), ...
        string(criteriaTable.Status(v)));
end
fprintf(fid,"Finite samples cannot prove complete workspace coverage.\n");
disp(criteriaTable);

function saveCheckpoint(path,q,position,sigma,manip,completedN,seed,methodName)
    % Write an intermediate file first so an interruption preserves the last
    % complete checkpoint. The checkpoint belongs only to Step 01L.1.
    temp=path+".pending.mat";
    save(temp,"q","position","sigma","manip", ...
        "completedN","seed","methodName","-v7.3");
    movefile(temp,path,"f");
end

function out=summarizeMethod(id,name,seed,P,sigmaMin,manip,Ns,hs,origin)
    rows=cell(numel(Ns),1); previousMin=[]; previousMax=[];
    previousCounts=zeros(1,3); previousSigma=[]; previousManip=[];
    for k=1:numel(Ns)
        N=Ns(k); current=P(1:N,:);
        lo=min(current,[],1); hi=max(current,[],1);
        sq=percentiles(sigmaMin(1:N)); mq=percentiles(manip(1:N));
        counts=zeros(1,3); new=zeros(1,3); rate=zeros(1,3);
        for v=1:3
            voxel=floor((current-origin)/hs(v));
            counts(v)=size(unique(voxel,"rows"),1);
            if k>1
                new(v)=counts(v)-previousCounts(v);
                rate(v)=new(v)/(N-Ns(k-1));
            else
                new(v)=NaN; rate(v)=NaN;
            end
        end
        if k==1
            boundaryDelta=NaN; sigmaDelta=NaN; manipDelta=NaN;
        else
            boundaryDelta=max(abs([lo-previousMin hi-previousMax]),[],"all");
            sigmaDelta=max(abs(sq-previousSigma)./max(abs(previousSigma),1e-6),[],"all");
            manipDelta=max(abs(mq-previousManip)./max(abs(previousManip),1e-6),[],"all");
        end
        rows{k}=table(id,name,seed,N,lo(1),hi(1),lo(2),hi(2), ...
            lo(3),hi(3),boundaryDelta,counts(1),counts(2),counts(3), ...
            new(1),new(2),new(3),rate(1),rate(2),rate(3), ...
            min(sigmaMin(1:N)),sq(1),sq(2),sq(3), ...
            min(manip(1:N)),mq(1),mq(2),mq(3), ...
            sigmaDelta,manipDelta,VariableNames=[ ...
            "MethodID","Method","Seed","N","MinX","MaxX", ...
            "MinY","MaxY","MinZ","MaxZ","BoundaryDelta_m", ...
            "OccupiedVoxels_1","OccupiedVoxels_2","OccupiedVoxels_3", ...
            "NewVoxels_1","NewVoxels_2","NewVoxels_3", ...
            "DiscoveryRate_1","DiscoveryRate_2","DiscoveryRate_3", ...
            "SigmaMinObserved","SigmaMinP05","SigmaMinMedian","SigmaMinP95", ...
            "ManipObservedMin","ManipP05","ManipMedian","ManipP95", ...
            "SigmaQuantileDeltaFraction","ManipQuantileDeltaFraction"]);
        previousMin=lo; previousMax=hi; previousCounts=counts;
        previousSigma=sq; previousManip=mq;
    end
    out=vertcat(rows{:});
end

function q=percentiles(x)
    x=sort(x(:)); p=[5 50 95]; pos=1+(numel(x)-1)*p/100;
    low=floor(pos); high=ceil(pos); frac=pos-low;
    q=reshape(x(low).*(1-frac)+x(high).*frac,1,[]);
end

function out=replicateSpread(S,Ns,hs)
    rows=cell(numel(Ns)*numel(hs),1); r=0;
    for k=1:numel(Ns)
        T=S(S.N==Ns(k) & S.MethodID>1,:);
        bounds=T{:, ["MinX","MaxX","MinY","MaxY","MinZ","MaxZ"]};
        for v=1:numel(hs)
            r=r+1; counts=T.("OccupiedVoxels_"+v);
            rows{r}=table(Ns(k),hs(v),max(max(bounds)-min(bounds)), ...
                mean(counts),std(counts), ...
                (max(counts)-min(counts))/mean(counts), ...
                max(T.SigmaMinMedian)-min(T.SigmaMinMedian), ...
                max(T.ManipMedian)-min(T.ManipMedian), ...
                (max(T.SigmaMinMedian)-min(T.SigmaMinMedian))/ ...
                    mean(T.SigmaMinMedian), ...
                (max(T.ManipMedian)-min(T.ManipMedian))/ ...
                    mean(T.ManipMedian), ...
                VariableNames=["N","VoxelSize_m","BoundaryRange_m", ...
                "MeanOccupied","StdOccupied","OccupiedRangeFraction", ...
                "SigmaMedianRange","ManipMedianRange", ...
                "SigmaMedianRangeFraction","ManipMedianRangeFraction"]);
        end
    end
    out=vertcat(rows{:});
end

function out=assessCoverage(S,R,Ns,hs)
    rows=cell(numel(hs),1);
    % Predeclared, resolution-dependent empirical criteria. Both final
    % doublings and every method must pass. Replicates must agree at final N.
    newVoxelLimit=[0.02 0.01 0.005];
    for v=1:numel(hs)
        final=S(S.N==Ns(end),:);
        prior=S(S.N==Ns(end-1),:);
        penultimate=S(S.N==Ns(end-1),:);
        prior2=S(S.N==Ns(end-2),:);
        frac1=prior.("NewVoxels_"+v)./prior2.("OccupiedVoxels_"+v);
        frac2=final.("NewVoxels_"+v)./prior.("OccupiedVoxels_"+v);
        newFrac=max([frac1;frac2]);
        boundary=max([final.BoundaryDelta_m;penultimate.BoundaryDelta_m]);
        dex=max([final.SigmaQuantileDeltaFraction; ...
            final.ManipQuantileDeltaFraction; ...
            penultimate.SigmaQuantileDeltaFraction; ...
            penultimate.ManipQuantileDeltaFraction]);
        repeat=R(R.N==Ns(end) & R.VoxelSize_m==hs(v),:);
        pass=newFrac<=newVoxelLimit(v) && boundary<=hs(v)/2 ...
            && dex<=0.02 && repeat.BoundaryRange_m<=hs(v) ...
            && repeat.OccupiedRangeFraction<=0.02 ...
            && repeat.SigmaMedianRangeFraction<=0.02 ...
            && repeat.ManipMedianRangeFraction<=0.02;
        status="Not yet established";
        if pass, status="Empirically stable at this resolution"; end
        rows{v}=table(hs(v),newVoxelLimit(v),newFrac,boundary,dex, ...
            repeat.BoundaryRange_m,repeat.OccupiedRangeFraction, ...
            pass,status,VariableNames=["VoxelSize_m","NewVoxelLimit", ...
            "MaxNewVoxelFraction","MaxBoundaryChange_m", ...
            "MaxDexterityQuantileChangeFraction", ...
            "SobolBoundaryRange_m","SobolOccupancyRangeFraction", ...
            "Pass","Status"]);
    end
    out=vertcat(rows{:});
end
