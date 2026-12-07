function baselines = designBaselinesV2(plants, weights, cfg)
%DESIGNBASELINESV2 Fair fixed-controller baselines with diagnostics.

fprintf('\n--- Designing v2 baselines ---\n');
midIdx = ceil(numel(plants.local)/2);
midPlant = plants.local(midIdx);
cand = weights.selected;

B = repmat(localEmpty(), 3, 1);
B(1) = localNominalHinf(midPlant, cand);
B(2) = localSingleRobust(plants, cand, cfg);
B(3) = localPid(midPlant);

baselines = struct('controllers', B, 'summary', localTable(B), ...
    'notes', 'controller_internal_stable is separate from nominal_closed_loop_stable; PID integrator is not a failure.');
save(fullfile(cfg.dataDir, 'baselines_v2.mat'), 'baselines');
writetable(baselines.summary, fullfile(cfg.tableDir, 'baseline_summary_v2.csv'));
end

function base = localNominalHinf(localPlant, cand)
base = localEmpty(); base.name = 'nominal_hinf_midrho_v2';
try
    P = buildTrackingGeneralizedPlant(localPlant, cand, struct('useUncertain', false));
    [K, ~, gamma] = hinfsyn(P,1,1);
    K = ss(K); [K, signNote] = localChooseSign(K, localPlant.G_nom);
    base = localFinalize(base.name, K, 'hinfsyn_tracking_plant', cand.label, gamma, localPlant.G_nom, signNote);
catch ME
    [K,~] = localManualPID(localPlant.rho);
    base = localFinalize(base.name, K, 'manual_pid_fallback', 'none', NaN, localPlant.G_nom, ME.message);
end
end

function base = localSingleRobust(plants, cand, cfg)
base = localEmpty(); base.name = 'single_robust_lti_mu_v2';
try
    th=plants.thetaNominal(:); rad=plants.thetaRadius(:); rhoGrid=plants.rhoGrid(:);
    rho=ureal('rho_v2', mean([rhoGrid(1) rhoGrid(end)]), 'Range', [rhoGrid(1) rhoGrid(end)]);
    th1=ureal('sr_th1', th(1), 'Range', sort([th(1)-rad(1), th(1)+rad(1)]));
    th2=ureal('sr_th2', th(2), 'Range', sort([th(2)-rad(2), th(2)+rad(2)]));
    th3=ureal('sr_th3', th(3), 'Range', sort([th(3)-rad(3), th(3)+rad(3)]));
    th4=ureal('sr_th4', th(4), 'Range', sort([th(4)-rad(4), th(4)+rad(4)]));
    localPlant = plants.local(ceil(numel(plants.local)/2));
    localPlant.G_unc = ss([0 1; th1+th2*rho th3], [0; th4], [1 0], 0);
    localPlant.P_unc = ss([0 1; th1+th2*rho th3], [[0; th4] [0;1]], [1 0], [0 0]);
    P = buildTrackingGeneralizedPlant(localPlant, cand, struct('useUncertain', true));
    [K, perf, info] = musyn(P,1,1,localMusynOptions(cfg.synthesis.maxIter));
    K = ss(K); [K, signNote] = localChooseSign(K, plants.local(ceil(numel(plants.local)/2)).G_nom);
    base = localFinalize(base.name, K, 'single_uncertain_rho_musyn_tracking', cand.label, localPerf(perf,info), plants.local(ceil(numel(plants.local)/2)).G_nom, signNote);
catch ME
    base = localNominalHinf(plants.local(ceil(numel(plants.local)/2)), cand);
    base.name = 'single_robust_lti_mu_v2';
    base.method = ['nominal_hinf_fallback: ' ME.message];
end
end

function base = localPid(localPlant)
base = localEmpty(); base.name = 'classical_pid_v2';
try
    K = pidtune(localPlant.G_nom, 'PIDF');
    K = ss(K); [K, signNote] = localChooseSign(K, localPlant.G_nom);
    base = localFinalize(base.name, K, 'pidtune', 'none', NaN, localPlant.G_nom, signNote);
catch ME
    [K,~] = localManualPID(localPlant.rho);
    base = localFinalize(base.name, K, 'manual_filtered_pid', 'none', NaN, localPlant.G_nom, ME.message);
end
end

function opts = localMusynOptions(maxIter)
try, opts = musynOptions('Display','short','MaxIter',maxIter,'MixedMU','on');
catch, opts = musynOptions; try, opts.MaxIter=maxIter; catch, end; end
end

function perf = localPerf(CLperf, info)
perf=NaN; if isnumeric(CLperf)&&~isempty(CLperf), perf=CLperf(1); return; end
try, vals=[info.PeakMu]; perf=min(vals(isfinite(vals))); catch, end
end

function [Kbest,note]=localChooseSign(K,G)
Kbest=K; note="unchecked";
try
    if isstable(feedback(G*K,1)), note="positive error sign stable";
    elseif isstable(feedback(G*(-K),1)), Kbest=-K; note="sign flipped for closed-loop stability"; end
catch
end
end

function base = localFinalize(name,K,method,weight,perf,G,note)
base=localEmpty(); base.name=name; base.K=K; base.data=localData(K); base.method=char(method);
base.weightLabel=char(weight); base.CLperf=perf; base.messages={char(note)}; base.order=base.data.nx;
try, base.controller_internal_stable=isstable(K); catch, base.controller_internal_stable=false; end
try, base.nominal_closed_loop_stable=isstable(feedback(G*K,1)); catch, base.nominal_closed_loop_stable=false; end
base.stable=base.nominal_closed_loop_stable;
end

function data=localData(K)
[A,B,C,D]=ssdata(ss(K)); data=struct('A',A,'B',B,'C',C,'D',D,'nx',size(A,1));
end

function [K,data]=localManualPID(rho)
Kp=7+1.2*rho; Ki=0.8; Kd=0.8; N=8; A=[0 0;0 -N]; B=[1;N]; C=[Ki -Kd*N]; D=Kp+Kd*N;
K=ss(A,B,C,D); data=struct('A',A,'B',B,'C',C,'D',D,'nx',2);
end

function base=localEmpty()
base=struct('name','','K',[],'data',[],'method','','weightLabel','','CLperf',NaN, ...
    'messages',{{}},'order',NaN,'stable',false,'controller_internal_stable',false, ...
    'nominal_closed_loop_stable',false);
end

function tbl=localTable(B)
n=numel(B); name=strings(n,1); method=strings(n,1); weight=strings(n,1); order=zeros(n,1);
CLperf=NaN(n,1); controller_internal_stable=false(n,1); nominal_closed_loop_stable=false(n,1);
for i=1:n
    name(i)=string(B(i).name); method(i)=string(B(i).method); weight(i)=string(B(i).weightLabel);
    order(i)=B(i).order; CLperf(i)=B(i).CLperf; controller_internal_stable(i)=B(i).controller_internal_stable;
    nominal_closed_loop_stable(i)=B(i).nominal_closed_loop_stable;
end
tbl=table(name,method,weight,order,CLperf,controller_internal_stable,nominal_closed_loop_stable, ...
    'VariableNames',{'name','method','weight','controller_order','CLperf','controller_internal_stable','nominal_closed_loop_stable'});
end
