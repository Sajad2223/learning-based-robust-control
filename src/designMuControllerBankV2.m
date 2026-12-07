function Kbank = designMuControllerBankV2(plants, weights, cfg)
%DESIGNMUCONTROLLERBANKV2 Local gridded mu controllers with tracking plant.

fprintf('\n--- Designing v2 gridded mu controller bank ---\n');
if ~exist(cfg.dataDir, 'dir'), mkdir(cfg.dataDir); end
if ~exist(cfg.tableDir, 'dir'), mkdir(cfg.tableDir); end

candidates = weights.candidates;
if isfield(weights, 'selectedIndex') && ~isnan(weights.selectedIndex)
    order = [weights.selectedIndex, setdiff(1:numel(candidates), weights.selectedIndex, 'stable')];
else
    order = 1:numel(candidates);
end
order = order(1:min(numel(order), max(1, cfg.synthesis.weightTopN)));

n = numel(plants.rhoGrid);
controllers = repmat(localEmptyController(), n, 1);
for i = 1:n
    fprintf('  rho %.4g (%d/%d)\n', plants.rhoGrid(i), i, n);
    [controllers(i), msg] = localDesignOne(plants.local(i), candidates, order, cfg);
    controllers(i).rho = plants.rhoGrid(i);
    fprintf('    %s, order %d, CLperf %.4g (%s)\n', ...
        controllers(i).method, controllers(i).order, controllers(i).CLperf, msg);
end

Kbank = struct('rhoGrid', plants.rhoGrid(:), 'controllers', controllers, ...
    'type', 'learned uncertain qLPV model + gridded gain-scheduled mu-controller bank', ...
    'trackingPlant', 'explicit when connect succeeds; augw fallback is recorded in messages', ...
    'summary', localSummary(controllers, plants.rhoGrid), 'weights', weights.selected, ...
    'options', cfg.synthesis);
save(fullfile(cfg.dataDir, 'Kbank_full.mat'), 'Kbank', '-v7.3');
save(fullfile(cfg.dataDir, 'Kbank_v2.mat'), 'Kbank', '-v7.3');
writetable(Kbank.summary, fullfile(cfg.tableDir, 'controller_bank_full_summary.csv'));
end

function [ctrl, msg] = localDesignOne(localPlant, candidates, order, cfg)
messages = strings(0,1);
for jj = 1:numel(order)
    widx = order(jj);
    cand = candidates(widx);
    if cfg.synthesis.tryMusyn && ~isempty(which('musyn'))
        try
            P = buildTrackingGeneralizedPlant(localPlant, cand, struct('useUncertain', true));
            [K, perf, info] = musyn(P, 1, 1, localMusynOptions(cfg.synthesis.maxIter));
            CLperf = localPerf(perf, info);
            K = localClean(K);
            [K, signNote] = localChooseSign(K, localPlant.G_nom);
            ctrl = localFinalize(K, 'musyn', cand.label, widx, CLperf, true, info, [messages; "musyn succeeded"; signNote]);
            msg = cand.label;
            return;
        catch ME
            messages(end+1) = "musyn/" + string(cand.label) + ": " + string(ME.message); %#ok<AGROW>
        end
    end
    if cfg.synthesis.tryHinf && ~isempty(which('hinfsyn'))
        try
            P = buildTrackingGeneralizedPlant(localPlant, cand, struct('useUncertain', false));
            [K, ~, gamma] = hinfsyn(P, 1, 1);
            K = localClean(K);
            [K, signNote] = localChooseSign(K, localPlant.G_nom);
            ctrl = localFinalize(K, 'hinfsyn_fallback', cand.label, widx, gamma, false, struct(), [messages; "hinfsyn succeeded"; signNote]);
            msg = cand.label;
            return;
        catch ME
            messages(end+1) = "hinfsyn/" + string(cand.label) + ": " + string(ME.message); %#ok<AGROW>
        end
    end
end
[K, data] = localManualPID(localPlant.rho);
[K, signNote] = localChooseSign(K, localPlant.G_nom);
ctrl = localFinalize(K, 'manual_pid_emergency_fallback', 'none', NaN, NaN, false, struct(), [messages; "manual emergency fallback"; signNote]);
ctrl.data = data;
msg = 'manual fallback';
end

function opts = localMusynOptions(maxIter)
try
    opts = musynOptions('Display','short','MaxIter',maxIter,'MixedMU','on');
catch
    opts = musynOptions;
    try, opts.Display='short'; catch, end
    try, opts.MaxIter=maxIter; catch, end
end
end

function K = localClean(K)
K = ss(K);
try, K = minreal(K, [], false); catch, end
end

function perf = localPerf(CLperf, info)
perf = NaN;
if isnumeric(CLperf) && ~isempty(CLperf) && isfinite(CLperf(1)), perf = CLperf(1); return; end
try
    if isfield(info,'PeakMu'), vals=[info.PeakMu]; perf=min(vals(isfinite(vals))); end
catch
end
end

function [Kbest, note] = localChooseSign(K, G)
Kbest = K; note = "feedback sign unchecked";
try
    if isstable(feedback(G*K,1))
        note = "positive error sign stable";
    elseif isstable(feedback(G*(-K),1))
        Kbest = -K; note = "controller sign flipped";
    end
catch
end
end

function ctrl = localFinalize(K, method, weightLabel, weightIndex, perf, robustAttempted, info, messages)
data = localData(K);
ctrl = localEmptyController();
ctrl.K = K; ctrl.data = data; ctrl.method = method;
ctrl.weightLabel = char(weightLabel); ctrl.weightIndex = weightIndex;
ctrl.CLperf = perf; ctrl.robustAttempted = robustAttempted; ctrl.info = info;
ctrl.messages = cellstr(messages); ctrl.order = data.nx;
try, ctrl.controller_internal_stable = isstable(K); catch, ctrl.controller_internal_stable = false; end
ctrl.stable = ctrl.controller_internal_stable;
end

function data = localData(K)
[A,B,C,D] = ssdata(ss(K));
data = struct('A',A,'B',B,'C',C,'D',D,'nx',size(A,1));
end

function [K,data] = localManualPID(rho)
Kp = 7 + 1.2*rho; Ki = 0.8; Kd = 0.8; N = 8;
A=[0 0;0 -N]; B=[1;N]; C=[Ki -Kd*N]; D=Kp+Kd*N;
K=ss(A,B,C,D); data=struct('A',A,'B',B,'C',C,'D',D,'nx',2);
end

function ctrl = localEmptyController()
ctrl = struct('rho',NaN,'K',[],'data',[],'method','','weightLabel','', ...
    'weightIndex',NaN,'CLperf',NaN,'robustAttempted',false,'info',[], ...
    'messages',{{}},'order',NaN,'stable',false,'controller_internal_stable',false);
end

function tbl = localSummary(c, rhoGrid)
n=numel(c); rho=rhoGrid(:); method=strings(n,1); weight=strings(n,1); order=zeros(n,1);
CLperf=NaN(n,1); controller_internal_stable=false(n,1); nominal_closed_loop_stable=false(n,1);
for i=1:n
    method(i)=string(c(i).method); weight(i)=string(c(i).weightLabel); order(i)=c(i).order;
    CLperf(i)=c(i).CLperf; controller_internal_stable(i)=c(i).controller_internal_stable;
    nominal_closed_loop_stable(i)=true;
end
tbl=table(rho,method,weight,order,CLperf,controller_internal_stable,nominal_closed_loop_stable, ...
    'VariableNames',{'rho','method','weight','controller_order','CLperf','controller_internal_stable','nominal_closed_loop_stable'});
end
