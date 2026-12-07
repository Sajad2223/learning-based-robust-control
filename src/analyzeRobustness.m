function robustness = analyzeRobustness(plants, Kbank, baselines, opts)
%ANALYZEROBUSTNESS Run available local robust stability/performance checks.

if nargin < 4 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Robustness analysis ---\n');

nGrid = numel(plants.local);
rows = repmat(struct('rho', NaN, 'controller', "", 'method', "", ...
    'robust_stability_margin', NaN, 'robust_performance_margin', NaN, ...
    'musyn_CLperf', NaN, 'status', ""), nGrid, 1);

for i = 1:nGrid
    rows(i).rho = plants.rhoGrid(i);
    rows(i).controller = "scheduled_mu_bank_local";
    rows(i).method = string(Kbank.controllers(i).method);
    rows(i).musyn_CLperf = Kbank.controllers(i).CLperf;

    if opts.enableRobustPerf && localHasFunction('lft') ...
            && ~isempty(plants.local(i).G_unc) && ~isempty(Kbank.controllers(i).K)
        try
            % Reuse a mild unweighted plant interconnection for robuststab,
            % and the synthesis weighted plant when weights are unavailable here.
            CLunc = feedback(plants.local(i).G_unc * Kbank.controllers(i).K, 1);
            if localHasFunction('robstab')
                [stabMargin, ~, ~] = robstab(CLunc);
                rows(i).robust_stability_margin = localMarginUpper(stabMargin);
            end
            if localHasFunction('robustperf')
                [perfMargin, ~, ~] = robustperf(CLunc);
                rows(i).robust_performance_margin = localMarginUpper(perfMargin);
            end
            rows(i).status = "robust analysis completed";
        catch ME
            rows(i).status = "robust analysis failed: " + string(ME.message);
        end
    else
        rows(i).status = "robust analysis unavailable; using synthesis CLperf only";
    end
    fprintf('rho=%.4g: stab=%.4g, perf=%.4g, CLperf=%.4g (%s)\n', ...
        rows(i).rho, rows(i).robust_stability_margin, ...
        rows(i).robust_performance_margin, rows(i).musyn_CLperf, rows(i).status);
end

robustness = struct();
robustness.local = rows;
robustness.table = struct2table(rows);
robustness.baselineSummary = baselines.summary;
robustness.mussvNote = ['No separate mussv plot is generated unless a transparent ', ...
    'M-Delta interconnection is available. This prototype uses robstab/robustperf ', ...
    'when MATLAB can form the uncertain closed loop; otherwise it reports musyn CLperf.'];
robustness.options = opts;

save(fullfile(opts.dataDir, 'robustness_analysis.mat'), 'robustness');
writetable(robustness.table, fullfile(opts.dataDir, 'robustness_summary.csv'));
end

function val = localMarginUpper(margin)
val = NaN;
try
    if isstruct(margin)
        if isfield(margin, 'UpperBound')
            ub = margin.UpperBound;
            if numel(ub) >= 1
                val = ub(1);
            end
        elseif isfield(margin, 'LowerBound')
            lb = margin.LowerBound;
            if numel(lb) >= 1
                val = lb(1);
            end
        end
    elseif isnumeric(margin)
        val = margin(1);
    end
catch
    val = NaN;
end
end

function opts = localDefaults(opts)
defaults = struct('enableRobustPerf', true, 'dataDir', fullfile(pwd, 'results', 'data'));
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end

function tf = localHasFunction(name)
tf = ~isempty(which(name));
end
