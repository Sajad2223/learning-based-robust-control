function tuned = tuneWeightsV2(plants, weights, model, data, cfg)
%TUNEWEIGHTSV2 Select weights using validation scenarios, not final tests.

fprintf('\n--- Tuning v2 weights on validation scenarios ---\n');
rows = repmat(struct('candidate','','score',Inf,'mean_rms_tracking',Inf, ...
    'mean_rms_control',Inf,'mean_saturation',Inf,'controller_order',NaN, ...
    'CLperf',NaN,'method',''), numel(weights.candidates), 1);

midIdx = ceil(numel(plants.local)/2);
for i = 1:numel(weights.candidates)
    cand = weights.candidates(i);
    fprintf('  candidate %s\n', cand.label);
    try
        ctrl = localDesignMiddle(plants.local(midIdx), cand, cfg);
        [meanE, meanU, sat] = localValidationScore(ctrl, model, data, cfg);
        robustPenalty = max(0, ctrl.CLperf - 1);
        score = meanE + 0.03*meanU + 5*sat + 0.002*ctrl.order + robustPenalty;
        rows(i) = struct('candidate', string(cand.label), 'score', score, ...
            'mean_rms_tracking', meanE, 'mean_rms_control', meanU, ...
            'mean_saturation', sat, 'controller_order', ctrl.order, ...
            'CLperf', ctrl.CLperf, 'method', string(ctrl.method));
    catch ME
        rows(i).candidate = string(cand.label);
        rows(i).method = "failed";
        rows(i).score = Inf;
        warning('tuneWeightsV2:candidateFailed', '%s failed: %s', cand.label, ME.message);
    end
end

tbl = struct2table(rows);
tbl = sortrows(tbl, 'score');
writetable(tbl, fullfile(cfg.tableDir, 'weight_sweep_summary.csv'));
idx = find(strcmp(string({weights.candidates.label}), string(tbl.candidate(1))), 1);
weights.selectedIndex = idx;
weights.selected = weights.candidates(idx);
tuned = weights;
tuned.sweep = tbl;
save(fullfile(cfg.dataDir, 'weights_v2.mat'), 'tuned');
localPlotSweep(tbl, cfg);
fprintf('Selected weight candidate: %s (score %.4g)\n', tuned.selected.label, tbl.score(1));
end

function ctrl = localDesignMiddle(localPlant, cand, cfg)
ctrl = struct('K', [], 'data', [], 'method', '', 'order', NaN, 'CLperf', NaN);
try
    if ~cfg.synthesis.tryMusyn
        error('tuneWeightsV2:musynDisabled', 'musyn disabled by configuration');
    end
    P = buildTrackingGeneralizedPlant(localPlant, cand, struct('useUncertain', true));
    [K, perf, info] = musyn(P, 1, 1, localMusynOptions(max(2, min(cfg.synthesis.maxIter, 4))));
    CLperf = localPerf(perf, info);
    method = 'musyn_mid_validation';
catch
    P = buildTrackingGeneralizedPlant(localPlant, cand, struct('useUncertain', false));
    [K, ~, CLperf] = hinfsyn(P, 1, 1);
    method = 'hinfsyn_mid_validation';
end
K = ss(K);
try, K = minreal(K, [], false); catch, end
[K, ~] = localChooseSign(K, localPlant.G_nom);
ctrl.K = K;
ctrl.data = localControllerData(K);
ctrl.method = method;
ctrl.order = ctrl.data.nx;
ctrl.CLperf = CLperf;
end

function [meanE, meanU, meanSat] = localValidationScore(ctrl, model, data, cfg)
bank = struct();
bank.rhoGrid = model.rhoTrainMax/2;
bank.controllers = localCtrlToBank(ctrl, 'validation_candidate');
base = struct('controllers', repmat(struct('name','','K',[],'data',[],'method','','weightLabel','','CLperf',NaN,'messages',{{}},'order',0,'stable',true),0,1));
simCfg = cfg;
simCfg.sim.T = min(5, data.validation(1).t(end));
simCfg.sim.dt = max(0.02, data.validation(1).t(2)-data.validation(1).t(1));
simCfg.mc.N = 1;
sim = simulateClosedLoopNonlinearV2(bank, [], model, cfg, 'validation_tuning');
tbl = sim.metrics;
mask = strcmp(string(tbl.controller), "scheduled_mu_bank_v2");
meanE = mean(tbl.rms_tracking_error_command(mask), 'omitnan');
meanU = mean(tbl.rms_control(mask), 'omitnan');
meanSat = mean(tbl.saturation_fraction(mask), 'omitnan');
end

function c = localCtrlToBank(ctrl, method)
c = struct('rho', 0, 'K', ctrl.K, 'data', ctrl.data, 'method', method, ...
    'weightLabel', '', 'weightIndex', NaN, 'CLperf', ctrl.CLperf, ...
    'robustAttempted', true, 'info', [], 'messages', {{}}, ...
    'order', ctrl.order, 'stable', true);
end

function opts = localMusynOptions(maxIter)
try
    opts = musynOptions('Display','off','MaxIter',maxIter,'MixedMU','on');
catch
    opts = musynOptions;
    try, opts.Display = 'off'; catch, end
    try, opts.MaxIter = maxIter; catch, end
end
end

function perf = localPerf(CLperf, info)
perf = NaN;
if isnumeric(CLperf) && ~isempty(CLperf), perf = CLperf(1); return; end
try
    if isfield(info, 'PeakMu')
        vals = [info.PeakMu]; perf = min(vals(isfinite(vals)));
    end
catch
end
end

function [Kbest, note] = localChooseSign(K, G)
Kbest = K; note = "unchecked";
try
    if isstable(feedback(G*K,1))
        note = "positive";
    elseif isstable(feedback(G*(-K),1))
        Kbest = -K; note = "flipped";
    end
catch
end
end

function data = localControllerData(K)
[A,B,C,D] = ssdata(ss(K));
data = struct('A',A,'B',B,'C',C,'D',D,'nx',size(A,1));
end

function localPlotSweep(tbl, cfg)
f = figure('Visible','off','Color','w');
scatter(tbl.mean_rms_tracking, tbl.mean_rms_control, 45, tbl.score, 'filled'); grid on; colorbar;
xlabel('validation RMS tracking'); ylabel('validation RMS control');
title('Weight sweep Pareto view');
if height(tbl) > 0
    hold on; scatter(tbl.mean_rms_tracking(1), tbl.mean_rms_control(1), 100, 'kp', 'filled');
    text(tbl.mean_rms_tracking(1), tbl.mean_rms_control(1), " selected " + string(tbl.candidate(1)));
end
util_savefig(f, fullfile(cfg.figDir, 'weight_sweep_pareto'));
close(f);
end
