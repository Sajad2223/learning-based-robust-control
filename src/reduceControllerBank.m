function Kred = reduceControllerBank(Kbank, plants, cfg)
%REDUCECONTROLLERBANK Try balanced reduction of local controllers.

fprintf('\n--- Reducing v2 controller bank ---\n');
save(fullfile(cfg.dataDir, 'Kbank_full.mat'), 'Kbank', '-v7.3');

controllers = Kbank.controllers;
rows = repmat(struct('rho',NaN,'original_order',NaN,'selected_order',NaN, ...
    'strict_pass',false,'rel_norm_degradation',NaN,'max_step_degradation',NaN, ...
    'reason',''), numel(controllers), 1);

for i = 1:numel(controllers)
    K0 = ss(controllers(i).K);
    G = plants.local(i).G_nom;
    base = localEval(G, K0);
    bestK = K0; bestOrder = controllers(i).order; bestReason = 'full_order_retained';
    strictPass = false; bestDeg = Inf; bestStep = Inf;
    for r = cfg.reduction.ordersToTry
        if r >= controllers(i).order, continue; end
        try
            Kr = localReduce(K0, r);
            ev = localEval(G, Kr);
            if ev.stable
                deg = max(0, (ev.normT - base.normT) / max(base.normT, eps));
                stepDeg = norm(ev.stepResponse(:) - base.stepResponse(:)) / max(base.stepNorm, eps);
                if deg <= cfg.reduction.normTolerance && stepDeg <= cfg.reduction.trackingTolerance
                    bestK = Kr; bestOrder = r; strictPass = true; bestDeg = deg; bestStep = stepDeg;
                    bestReason = 'strict_tolerance_pass';
                    break;
                elseif deg + stepDeg < bestDeg + bestStep
                    bestK = Kr; bestOrder = r; bestDeg = deg; bestStep = stepDeg;
                    bestReason = 'best_stable_relaxed_reduction';
                end
            end
        catch ME
            bestReason = ['reduction_try_failed: ' ME.message];
        end
    end
    controllers(i).K = bestK;
    controllers(i).data = localData(bestK);
    controllers(i).order = controllers(i).data.nx;
    controllers(i).reduction = struct('originalOrder', Kbank.controllers(i).order, ...
        'selectedOrder', controllers(i).order, 'strictPass', strictPass, 'reason', bestReason);
    rows(i) = struct('rho', Kbank.rhoGrid(i), 'original_order', Kbank.controllers(i).order, ...
        'selected_order', controllers(i).order, 'strict_pass', strictPass, ...
        'rel_norm_degradation', bestDeg, 'max_step_degradation', bestStep, 'reason', bestReason);
    fprintf('  rho %.3g: %d -> %d (%s)\n', Kbank.rhoGrid(i), rows(i).original_order, rows(i).selected_order, bestReason);
end

Kred = Kbank;
Kred.controllers = controllers;
Kred.reductionSummary = struct2table(rows);
Kred.summary = localSummary(controllers, Kbank.rhoGrid);
Kred.type = [Kbank.type ' (reduced controllers when validated)'];
save(fullfile(cfg.dataDir, 'Kbank_reduced.mat'), 'Kred', '-v7.3');
writetable(Kred.reductionSummary, fullfile(cfg.tableDir, 'controller_reduction_summary.csv'));
writetable(Kred.summary, fullfile(cfg.tableDir, 'controller_bank_reduced_summary.csv'));
localPlot(rows, cfg);
end

function Kr = localReduce(K, r)
try
    Kr = balred(K, r);
catch
    rs = reducespec(K, 'balanced');
    rs.Options.Goal = "relative";
    rs.Order = r;
    Kr = getrom(rs);
end
Kr = ss(Kr);
try, Kr = minreal(Kr, [], false); catch, end
end

function ev = localEval(G, K)
ev = struct('stable', false, 'normT', Inf, 'stepErr', Inf, 'stepNorm', 1, 'stepResponse', []);
try
    T = feedback(G*K, 1);
    ev.stable = isstable(T);
    try, ev.normT = norm(T, inf); catch, ev.normT = Inf; end
    tt = linspace(0, 6, 250);
    y = step(T, tt);
    ev.stepResponse = y(:);
    ev.stepNorm = norm(y(:));
    ev.stepErr = 0;
catch
end
end

function data = localData(K)
[A,B,C,D] = ssdata(ss(K));
data = struct('A',A,'B',B,'C',C,'D',D,'nx',size(A,1));
end

function tbl = localSummary(c, rhoGrid)
n=numel(c); rho=rhoGrid(:); order=zeros(n,1); method=strings(n,1); weight=strings(n,1); CLperf=NaN(n,1);
for i=1:n
    method(i)=string(c(i).method); weight(i)=string(c(i).weightLabel); order(i)=c(i).order; CLperf(i)=c(i).CLperf;
end
tbl=table(rho,method,weight,order,CLperf,'VariableNames',{'rho','method','weight','controller_order','CLperf'});
end

function localPlot(rows, cfg)
tbl=struct2table(rows);
f=figure('Visible','off','Color','w');
bar(categorical(string(tbl.rho)), [tbl.original_order tbl.selected_order]);
ylabel('controller order'); xlabel('rho'); grid on;
legend({'full','reduced'}, 'Location','best');
title('Controller order before and after reduction');
util_savefig(f, fullfile(cfg.figDir, 'controller_order_before_after'));
util_savefig(f, fullfile(cfg.figDir, 'controller_order_reduction_v2'));
close(f);
end
