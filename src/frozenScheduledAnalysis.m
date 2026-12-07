function frozen = frozenScheduledAnalysis(Kbank, model, cfg, label)
%FROZENSCHEDULEDANALYSIS Frozen-time analysis of blended scheduled bank.

if nargin < 4, label = 'reduced'; end
fprintf('\n--- Frozen scheduled analysis (%s) ---\n', label);
rhoDense = linspace(0, min(2.5, 1.15*model.rhoTrainMax), cfg.frozen.nDense).';
rows = repmat(struct('rho',NaN,'max_real_pole',NaN,'min_damping',NaN, ...
    'sensitivity_peak',NaN,'complementary_peak',NaN,'dc_gain',NaN,'stable',false), numel(rhoDense),1);
for i=1:numel(rhoDense)
    rho = rhoDense(i);
    K = localBlend(Kbank, rho);
    th = model.theta(:);
    G = ss([0 1; th(1)+th(2)*rho th(3)], [0; th(4)], [1 0], 0);
    try
        T = feedback(G*K,1);
        S = feedback(1,G*K);
        p = pole(T);
        rows(i).rho = rho;
        rows(i).max_real_pole = max(real(p));
        rows(i).min_damping = localMinDamping(p);
        rows(i).stable = isstable(T);
        try, rows(i).sensitivity_peak = norm(S,inf); catch, rows(i).sensitivity_peak=NaN; end
        try, rows(i).complementary_peak = norm(T,inf); catch, rows(i).complementary_peak=NaN; end
        rows(i).dc_gain = dcgain(T);
    catch
        rows(i).rho = rho;
    end
end
tbl = struct2table(rows);
frozen = struct('table', tbl, 'label', label);
writetable(tbl, fullfile(cfg.tableDir, ['frozen_scheduled_analysis_' label '.csv']));
writetable(tbl, fullfile(cfg.tableDir, 'frozen_scheduled_analysis.csv'));
localPlots(tbl, Kbank, cfg, label);
end

function K = localBlend(Kbank, rho)
alpha = interpolationWeights(rho, Kbank.rhoGrid);
K = 0;
for i=1:numel(Kbank.controllers)
    K = K + alpha(i) * ss(Kbank.controllers(i).K);
end
K = ss(K);
end

function z = localMinDamping(p)
if isempty(p), z=NaN; return; end
wn = abs(p);
zeta = -real(p)./max(wn,eps);
z = min(zeta);
end

function localPlots(tbl, Kbank, cfg, label)
f=figure('Visible','off','Color','w');
tiledlayout(f,2,1,'TileSpacing','compact');
nexttile; plot(tbl.rho, tbl.max_real_pole,'LineWidth',1.3); grid on;
ylabel('max Re pole'); title(['Frozen scheduled poles (' label ')']);
nexttile; plot(tbl.rho, tbl.min_damping,'LineWidth',1.3); grid on;
xlabel('rho'); ylabel('min damping');
util_savefig(f, fullfile(cfg.figDir, ['frozen_scheduled_poles_' label]));
util_savefig(f, fullfile(cfg.figDir, 'frozen_scheduled_poles'));
close(f);

f=figure('Visible','off','Color','w');
plot(tbl.rho, tbl.sensitivity_peak,'LineWidth',1.3); hold on;
plot(tbl.rho, tbl.complementary_peak,'LineWidth',1.3); grid on;
xlabel('rho'); ylabel('Hinf norm'); legend({'S peak','T peak'},'Location','best');
title(['Frozen scheduled norms (' label ')']);
util_savefig(f, fullfile(cfg.figDir, ['frozen_scheduled_norms_' label]));
util_savefig(f, fullfile(cfg.figDir, 'frozen_scheduled_norms'));
close(f);

rhoEx = linspace(Kbank.rhoGrid(1), Kbank.rhoGrid(end), 200).';
A = interpolationWeights(rhoEx, Kbank.rhoGrid);
f=figure('Visible','off','Color','w');
plot(rhoEx,A,'LineWidth',1.1); grid on; xlabel('rho'); ylabel('alpha_i');
title('Scheduling interpolation weights');
util_savefig(f, fullfile(cfg.figDir, 'scheduling_weights_example'));
close(f);
end
