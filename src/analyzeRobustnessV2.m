function robustness = analyzeRobustnessV2(plants, Kbank, frozen, cfg)
%ANALYZEROBUSTNESSV2 Robust margins with explicit pass/fail semantics.

fprintf('\n--- Robustness analysis v2 ---\n');
n = numel(plants.rhoGrid);
rows = repmat(struct('rho',NaN,'robust_stability_lower',NaN,'robust_stability_upper',NaN, ...
    'robust_performance_lower',NaN,'robust_performance_upper',NaN, ...
    'robust_stability_pass',false,'robust_performance_pass',false, ...
    'robust_stability_status',"",'robust_performance_status',"",'method',""), n,1);
for i=1:n
    rows(i).rho = plants.rhoGrid(i);
    rows(i).method = string(Kbank.controllers(i).method);
    try
        CL = feedback(plants.local(i).G_unc * Kbank.controllers(i).K, 1);
        if ~isempty(which('robstab'))
            [m,~,rep] = robstab(CL); %#ok<ASGLU>
            [lb,ub] = localBounds(m);
            rows(i).robust_stability_lower=lb; rows(i).robust_stability_upper=ub;
            [pass,status] = localPass(lb,ub);
            rows(i).robust_stability_pass=pass; rows(i).robust_stability_status=status;
        end
        if ~isempty(which('robustperf'))
            [m,~,rep] = robustperf(CL); %#ok<ASGLU>
            [lb,ub] = localBounds(m);
            rows(i).robust_performance_lower=lb; rows(i).robust_performance_upper=ub;
            [pass,status] = localPass(lb,ub);
            rows(i).robust_performance_pass=pass; rows(i).robust_performance_status=status;
        end
    catch ME
        rows(i).robust_stability_status = "analysis failed: " + string(ME.message);
        rows(i).robust_performance_status = rows(i).robust_stability_status;
    end
    fprintf('  rho %.3g: robstab %s, robustperf %s\n', rows(i).rho, rows(i).robust_stability_status, rows(i).robust_performance_status);
end
tbl = struct2table(rows);
robustness = struct('table', tbl, 'frozen', frozen, ...
    'marginInterpretation', 'For robstab/robustperf margins, lower bound > 1 is certified pass; upper bound < 1 is certified fail; otherwise indeterminate.');
writetable(tbl, fullfile(cfg.tableDir, 'robustness_summary_v2.csv'));
save(fullfile(cfg.dataDir, 'robustness_v2.mat'), 'robustness');
localPlots(tbl, cfg);
end

function [lb,ub] = localBounds(m)
lb=NaN; ub=NaN;
try
    if isstruct(m)
        if isfield(m,'LowerBound'), lb=m.LowerBound(1); end
        if isfield(m,'UpperBound'), ub=m.UpperBound(1); end
    elseif isnumeric(m)
        lb=m(1); ub=m(1);
    end
catch
end
end

function [pass,status] = localPass(lb,ub)
pass = false;
if isfinite(lb) && lb > 1
    pass = true; status = "certified_pass_lower_bound_gt_1";
elseif isfinite(ub) && ub < 1
    status = "certified_fail_upper_bound_lt_1";
else
    status = "indeterminate_contains_1_or_missing_bound";
end
end

function localPlots(tbl, cfg)
f=figure('Visible','off','Color','w');
plot(tbl.rho,tbl.robust_stability_lower,'o-','LineWidth',1.2); hold on;
plot(tbl.rho,tbl.robust_performance_lower,'s-','LineWidth',1.2);
yline(1,'k--'); grid on; xlabel('rho'); ylabel('margin lower bound');
legend({'robstab lower','robustperf lower','pass threshold'},'Location','best');
title('Robust margin lower bounds');
util_savefig(f, fullfile(cfg.figDir, 'robustness_bounds_v2'));
close(f);

f=figure('Visible','off','Color','w');
bar(categorical(string(tbl.rho)), [tbl.robust_stability_pass tbl.robust_performance_pass]);
ylim([0 1.1]); grid on; ylabel('pass flag'); xlabel('rho');
legend({'robust stability','robust performance'},'Location','best');
title('Robust pass/fail interpretation');
util_savefig(f, fullfile(cfg.figDir, 'robustness_pass_fail_v2'));
close(f);
end
