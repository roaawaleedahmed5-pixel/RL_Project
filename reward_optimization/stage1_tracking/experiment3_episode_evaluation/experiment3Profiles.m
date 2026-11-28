function profiles = experiment3Profiles(N)
% Signed longitudinal and lateral desired errors in mm, at states k=0:N.
% Synthetic profiles evaluate the norm. Physical profiles evaluate measured TCP error.
k = (0:N)';
rows = {
    "accurate","A",[0 N],[0 0],0,0,NaN
    "hold2","A",[0 40 N],[0 2 2],0,0,NaN
    "hold5","A",[0 40 N],[0 5 5],0,0,NaN
    "hold10","A",[0 40 N],[0 10 10],0,0,NaN
    "hold15","A",[0 40 N],[0 15 15],0,0,NaN
    "hold19","A",[0 50 N],[0 19.5 19.5],0,0,NaN
    "stationary6","B",[0 N],[0 .30*N],0,0,NaN
    "stationary8","B",[0 N],[0 .40*N],0,0,NaN
    "stationary10","B",[0 N],[0 .50*N],0,0,NaN
    "partial","B",[0 N],[0 .25*N],0,0,NaN
    "hold25","B",[0 60 N],[0 25 25],0,0,NaN
    "hold40","B",[0 90 N],[0 40 40],0,0,NaN
    "hold60","B",[0 135 N],[0 60 60],0,0,NaN
    "hold100","B",[0 220 N],[0 100 100],0,0,NaN
    "parallel60","B",[0 145 N],[0 0 0],0,0,NaN
    "growth","B",[0 120 N],[0 60 130],0,0,NaN
    "fast","C",[0 120 151 190 N],[0 60 0 0 0],0,0,120
    "gradual","C",[0 120 260 N],[0 60 0 0],0,0,120
    "medium_recovery","C",[0 80 130 N],[0 40 0 0],0,0,80
    "large_recovery","C",[0 200 250 N],[0 100 0 0],0,0,200
    "late_recovery","C",[0 220 291 350 N],[0 100 100 0 0],0,0,291
    "failed_recovery","C",[0 120 250 N],[0 60 35 55],0,0,120
    "osc_inside","D",[0 40 N],[0 5 5],3,40,NaN
    "osc_cross","D",[0 50 N],[0 19.5 19.5],3,40,NaN
    "overshoot","D",[0 60 90 110 N],[0 25 -5 0 0],0,0,60
    "aggressive","D",[0 N],[0 0],0,0,NaN
    "excellent_late_loss","E",[0 350 399 N],[0 0 23 23.4],0,0,NaN
    "poor_early_success","E",[0 200 260 N],[0 90 0 0],0,0,200
    "brief_violation","E",[0 240 305 320 335 365 N],[0 0 18 21 18 0 0],0,0,NaN
    "sustained_violation","E",[0 240 308 N],[0 0 26 26],0,0,NaN
};
profiles = table('Size',[size(rows,1),5], ...
    'VariableTypes',["string","string","cell","cell","double"], ...
    'VariableNames',["ID","Group","AlongMM","LateralMM","RecoveryStart"]);
for j = 1:size(rows,1)
    t = rows(j,:);
    along = interp1(t{3},t{4},k);
    lateral = zeros(size(k));
    if t{5}>0
        phase = max(k-t{3}(2),0);
        along = along+t{5}*sin(2*pi*phase/t{6});
    elseif t{1}=="parallel60"
        lateral = interp1([0 145 N],[0 60 60],k);
    elseif t{1}=="aggressive"
        lateral(2:end) = 1.5*(-1).^k(2:end);
    end
    profiles(j,:) = {t{1},t{2},{along},{lateral},t{7}};
end
assert(all(cellfun(@(x) x(1)==0,profiles.AlongMM)));
end
