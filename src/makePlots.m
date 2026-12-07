function figures = makePlots(data, model, uncertainty, plants, Kbank, baselines, simResults, robustness, opts)
%MAKEPLOTS Save reproducible non-GUI figures for the demo.

if nargin < 9 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.figDir, 'dir')
    mkdir(opts.figDir);
end

fprintf('\n--- Making plots ---\n');
figures = strings(0, 1);

figures(end+1) = localPlotOpenLoop(data, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotDerivativeFit(model, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotParameterIntervals(model, uncertainty, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotSynthesisPerformance(Kbank, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotTracking(simResults, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotControlEffort(simResults, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotPhasePortrait(simResults, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotMetricBars(simResults, opts.figDir); %#ok<AGROW>
figures(end+1) = localPlotRobustness(robustness, plants, opts.figDir); %#ok<AGROW>

figures = cellstr(figures);
save(fullfile(fileparts(opts.figDir), 'data', 'figure_files.mat'), 'figures');
fprintf('Saved %d figure groups under %s\n', numel(figures), opts.figDir);
end

function fileBase = localPlotOpenLoop(data, figDir)
tr = data.train(1);
te = data.test(1);
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'open_loop_data');
tiledlayout(f, 3, 1, 'TileSpacing', 'compact');
nexttile; plot(tr.t, tr.u, 'b', te.t, te.u, 'r--'); grid on;
ylabel('u'); legend({'train', 'test'}, 'Location', 'best');
title('Open-loop inputs');
nexttile; plot(tr.t, tr.x(:,1), 'b', te.t, te.x(:,1), 'r--'); grid on;
ylabel('x1 / y'); title('Position trajectories');
nexttile; plot(tr.t, tr.x(:,2), 'b', te.t, te.x(:,2), 'r--'); grid on;
ylabel('x2'); xlabel('time (s)'); title('Velocity trajectories');
fileBase = fullfile(figDir, '01_open_loop_trajectories');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotDerivativeFit(model, figDir)
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'derivative_fit');
idx = round(linspace(1, numel(model.train.x2dotTrue), min(5000, numel(model.train.x2dotTrue))));
scatter(model.train.x2dotTrue(idx), model.train.x2dotPred(idx), 8, 'filled', ...
    'MarkerFaceAlpha', 0.35); hold on; grid on;
lims = [min(model.train.x2dotTrue(idx)), max(model.train.x2dotTrue(idx))];
plot(lims, lims, 'k-', 'LineWidth', 1.2);
xlabel('true x2dot'); ylabel('predicted x2dot');
title(sprintf('qLPV derivative fit, train RMSE %.3g, test RMSE %.3g', ...
    model.train.rmse, model.test.rmse));
axis tight;
fileBase = fullfile(figDir, '02_derivative_fit');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotParameterIntervals(model, uncertainty, figDir)
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'parameter_intervals');
x = 1:numel(model.theta);
errLow = model.theta - uncertainty.ciLow;
errHigh = uncertainty.ciHigh - model.theta;
errorbar(x, model.theta, errLow, errHigh, 'o', 'LineWidth', 1.2); hold on; grid on;
plot(x, model.trueTheta, 'kx', 'MarkerSize', 9, 'LineWidth', 1.8);
xticks(x); xticklabels(model.thetaNames); xtickangle(20);
ylabel('coefficient value');
legend({'estimate and CI', 'true value'}, 'Location', 'best');
title('Learned qLPV coefficients and conservative uncertainty');
fileBase = fullfile(figDir, '03_parameter_uncertainty');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotSynthesisPerformance(Kbank, figDir)
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'synthesis_performance');
rho = Kbank.rhoGrid(:);
perf = Kbank.summary.CLperf;
plot(rho, perf, 'o-', 'LineWidth', 1.4); grid on;
xlabel('rho grid'); ylabel('CLperf or fallback metric');
title('Local synthesis performance versus scheduling grid');
for i = 1:numel(rho)
    text(rho(i), perf(i), " " + string(Kbank.summary.method(i)), 'FontSize', 8);
end
fileBase = fullfile(figDir, '04_local_synthesis_performance');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotTracking(simResults, figDir)
records = localScenarioRecords(simResults, 'step_tracking');
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'tracking_comparison');
hold on; grid on;
if ~isempty(records)
    plot(records(1).t, records(1).signals.r, 'k--', 'LineWidth', 1.4);
end
for i = 1:numel(records)
    plot(records(i).t, records(i).signals.y, 'LineWidth', 1.2);
end
xlabel('time (s)'); ylabel('y');
legend([{'reference'}, {records.controller}], 'Interpreter', 'none', 'Location', 'best');
title('Nonlinear closed-loop tracking comparison');
fileBase = fullfile(figDir, '05_closed_loop_tracking');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotControlEffort(simResults, figDir)
records = localScenarioRecords(simResults, 'step_tracking');
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'control_effort');
hold on; grid on;
for i = 1:numel(records)
    plot(records(i).t, records(i).signals.u, 'LineWidth', 1.2);
end
xlabel('time (s)'); ylabel('u saturated');
legend({records.controller}, 'Interpreter', 'none', 'Location', 'best');
title('Control effort comparison');
fileBase = fullfile(figDir, '06_control_effort');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotPhasePortrait(simResults, figDir)
records = localScenarioRecords(simResults, 'regulation_nonzero_x0');
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'phase_portrait');
hold on; grid on;
for i = 1:numel(records)
    plot(records(i).x(:,1), records(i).x(:,2), 'LineWidth', 1.2);
end
xlabel('x1'); ylabel('x2');
legend({records.controller}, 'Interpreter', 'none', 'Location', 'best');
title('Closed-loop phase portrait');
fileBase = fullfile(figDir, '07_phase_portrait');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotMetricBars(simResults, figDir)
tbl = simResults.metrics;
controllers = unique(tbl.controller, 'stable');
rmsE = zeros(numel(controllers), 1);
rmsU = zeros(numel(controllers), 1);
for i = 1:numel(controllers)
    idx = tbl.controller == controllers(i);
    rmsE(i) = mean(tbl.rms_tracking_error(idx), 'omitnan');
    rmsU(i) = mean(tbl.rms_control(idx), 'omitnan');
end
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'metric_bars');
tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
nexttile; bar(categorical(controllers), rmsE); grid on;
ylabel('mean RMS tracking error'); xtickangle(25);
nexttile; bar(categorical(controllers), rmsU); grid on;
ylabel('mean RMS control'); xtickangle(25);
title(f.Children(end), 'Closed-loop summary metrics');
fileBase = fullfile(figDir, '08_summary_metrics');
util_savefig(f, fileBase);
close(f);
end

function fileBase = localPlotRobustness(robustness, plants, figDir)
tbl = robustness.table;
f = figure('Visible', 'off', 'Color', 'w', 'Name', 'robustness_bounds');
hold on; grid on;
plot(plants.rhoGrid, tbl.musyn_CLperf, 'o-', 'LineWidth', 1.2);
legendEntries = {'musyn CLperf'};
if any(isfinite(tbl.robust_stability_margin))
    plot(plants.rhoGrid, tbl.robust_stability_margin, 's-', 'LineWidth', 1.2);
    legendEntries{end+1} = 'robstab margin'; %#ok<AGROW>
end
if any(isfinite(tbl.robust_performance_margin))
    plot(plants.rhoGrid, tbl.robust_performance_margin, 'd-', 'LineWidth', 1.2);
    legendEntries{end+1} = 'robustperf margin'; %#ok<AGROW>
end
xlabel('rho grid'); ylabel('reported bound/margin');
legend(legendEntries, 'Location', 'best');
title('Local robust analysis bounds when available');
fileBase = fullfile(figDir, '09_robustness_bounds');
util_savefig(f, fileBase);
close(f);
end

function records = localScenarioRecords(simResults, scenarioName)
mask = arrayfun(@(r) strcmp(r.scenario, scenarioName), simResults.records);
records = simResults.records(mask);
end

function opts = localDefaults(opts)
defaults = struct('figDir', fullfile(pwd, 'results', 'figures'));
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end
