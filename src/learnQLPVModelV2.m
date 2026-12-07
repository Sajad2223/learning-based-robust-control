function model = learnQLPVModelV2(data, cfg)
%LEARNQLPVMODELV2 qLPV regression plus discovery and rollout diagnostics.

if nargin < 2 || isempty(cfg)
    cfg = makeConfigV2('fast');
end
opts = cfg.learning;
if ~exist(opts.dataDir, 'dir'), mkdir(opts.dataDir); end
if ~exist(opts.tableDir, 'dir'), mkdir(opts.tableDir); end

fprintf('\n--- Learning v2 qLPV model (%s) ---\n', data.mode);

data = localEnsureDerivatives(data, opts);
[PhiTr, yTr, auxTr] = localRows(data.train, data.options.useTrueDerivatives);
[PhiVa, yVa, auxVa] = localRows(data.validation, data.options.useTrueDerivatives);
[PhiTe, yTe, auxTe] = localRows(data.test, data.options.useTrueDerivatives);

[theta, fitMethod, condNum, lambda] = localFit(PhiTr, yTr, opts);
predTr = PhiTr * theta;
predVa = PhiVa * theta;
predTe = PhiTe * theta;

params = data.params;
trueTheta = [-params.k0/params.m; -params.k3/params.m; -params.c/params.m; params.b/params.m];
thetaNames = {'theta1_x1'; 'theta2_rho_x1'; 'theta3_x2'; 'theta4_u'};

disc = localDiscovery(data, opts);

model = struct();
model.mode = data.mode;
model.theta = theta(:);
model.trueTheta = trueTheta(:);
model.thetaNames = thetaNames;
model.fitMethod = fitMethod;
model.conditionNumber = condNum;
model.ridgeLambda = lambda;
model.params = params;
model.dataOptions = data.options;
model.train = localFitSet(PhiTr, yTr, predTr, auxTr);
model.validation = localFitSet(PhiVa, yVa, predVa, auxVa);
model.test = localFitSet(PhiTe, yTe, predTe, auxTe);
model.discovery = disc;
model.rhoTrainMax = max(auxTr.rho);
model.trainingEnvelope = struct('x1MaxAbs', max(abs(auxTr.x1)), ...
    'x2MaxAbs', max(abs(auxTr.x2)), 'uMaxAbs', max(abs(auxTr.u)), ...
    'rhoMax', max(auxTr.rho));
model.rollout = localRolloutDiagnostics(data, model);
model.residualAutocorr = localAutocorr(model.validation.residual, 40);
model.created = char(datetime('now'));

fprintf('Mode %s: %s, cond(Phi''Phi)=%.3e\n', data.mode, fitMethod, condNum);
fprintf('Theta estimate: [% .6f % .6f % .6f % .6f]\n', theta);
fprintf('Train/validation/test derivative RMSE: %.4g / %.4g / %.4g\n', ...
    model.train.rmse, model.validation.rmse, model.test.rmse);
fprintf('Validation/test rollout RMSE: %.4g / %.4g\n', ...
    model.rollout.validationMeanRmse, model.rollout.testMeanRmse);

save(fullfile(opts.dataDir, ['learned_model_' data.mode '.mat']), 'model', 'data', '-v7.3');
writetable(localThetaTable(model), fullfile(opts.tableDir, ['model_summary_' data.mode '.csv']));
localPlotFit(model, opts);
end

function data = localEnsureDerivatives(data, opts)
sets = {'train','validation','test'};
for s = 1:numel(sets)
    tr = data.(sets{s});
    needEst = ~data.options.useTrueDerivatives;
    if needEst || isempty(tr(1).xdot_est)
        estOpts = struct('mode', data.mode, 'figDir', opts.figDir);
        [tr, diag] = estimateDerivativesV2(tr, estOpts); %#ok<NASGU>
        data.(sets{s}) = tr;
    end
end
end

function [Phi, y, aux] = localRows(trajs, useTrue)
Phi = []; y = [];
aux = struct('x1', [], 'x2', [], 'u', [], 'rho', [], 'x1dot', [], 'trajId', []);
for k = 1:numel(trajs)
    tr = trajs(k);
    if useTrue
        dx = tr.xdot_true;
        x = tr.x;
    else
        dx = tr.xdot_est;
        x = tr.x_meas;
    end
    idx = (3:numel(tr.t)-2).';
    x1 = x(idx,1);
    x2 = x(idx,2);
    rho = x1.^2;
    u = tr.u(idx);
    Phi = [Phi; [x1, rho.*x1, x2, u]]; %#ok<AGROW>
    y = [y; dx(idx,2)]; %#ok<AGROW>
    aux.x1 = [aux.x1; x1]; %#ok<AGROW>
    aux.x2 = [aux.x2; x2]; %#ok<AGROW>
    aux.u = [aux.u; u]; %#ok<AGROW>
    aux.rho = [aux.rho; rho]; %#ok<AGROW>
    aux.x1dot = [aux.x1dot; dx(idx,1)]; %#ok<AGROW>
    aux.trajId = [aux.trajId; k*ones(numel(idx),1)]; %#ok<AGROW>
end
end

function [theta, method, condNum, lambda] = localFit(Phi, y, opts)
G = Phi.' * Phi;
condNum = cond(G);
lambda = 0;
theta = [];
method = 'ordinary least squares';
if opts.useRobustRegression && exist('robustfit', 'file') == 2
    try
        theta = robustfit(Phi, y, [], [], 'off');
        method = 'robustfit bisquare';
    catch
        theta = [];
    end
end
if isempty(theta)
    if condNum > opts.ridgeThreshold
        lambda = opts.ridgeScale * trace(G) / size(G,1);
        method = 'ridge least squares';
    end
    theta = (G + lambda*eye(size(G))) \ (Phi.' * y);
end
end

function fs = localFitSet(Phi, y, pred, aux)
res = y - pred;
fs = struct('Phi', Phi, 'x2dotTarget', y, 'x2dotPred', pred, ...
    'residual', res, 'rmse', sqrt(mean(res.^2)), ...
    'meanResidual', mean(res), 'stdResidual', std(res), ...
    'maxAbsResidual', max(abs(res)), 'aux', aux);
end

function disc = localDiscovery(data, opts)
[~, y, aux] = localRows(data.train, data.options.useTrueDerivatives);
X = [aux.x1, aux.x1.^3, aux.x2, aux.u, aux.x1.^5, aux.x1.*aux.x2, abs(aux.x2).*aux.x2];
names = {'x1'; 'x1_3'; 'x2'; 'u'; 'x1_5'; 'x1_x2'; 'absx2_x2'};
[thetaAll, method, condNum, lambda] = localFit(X, y, opts);
[~, yv, av] = localRows(data.validation, data.options.useTrueDerivatives);
Xv = [av.x1, av.x1.^3, av.x2, av.u, av.x1.^5, av.x1.*av.x2, abs(av.x2).*av.x2];
resV = yv - Xv*thetaAll;
disc = struct('names', {names}, 'theta', thetaAll, 'method', method, ...
    'conditionNumber', condNum, 'ridgeLambda', lambda, ...
    'validationRmse', sqrt(mean(resV.^2)));
end

function rollout = localRolloutDiagnostics(data, model)
sets = {'validation','test'};
for s = 1:numel(sets)
    tr = data.(sets{s});
    rmsVals = zeros(numel(tr),1);
    for k = 1:numel(tr)
        t = tr(k).t;
        u = tr(k).u;
        d = tr(k).d;
        x0 = tr(k).x(1,:).';
        theta = model.theta(:);
        rhs = @(tt, x) [x(2); theta(1)*x(1) + theta(2)*(x(1)^2)*x(1) + theta(3)*x(2) + theta(4)*interp1(t,u,tt,'linear','extrap') + interp1(t,d,tt,'linear','extrap')/model.params.m];
        try
            [~, xhat] = ode45(rhs, t, x0, odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',0.05));
            rmsVals(k) = sqrt(mean((xhat(:,1) - tr(k).x(:,1)).^2));
        catch
            rmsVals(k) = Inf;
        end
    end
    rollout.([sets{s} 'Rmse']) = rmsVals;
    rollout.([sets{s} 'MeanRmse']) = mean(rmsVals(isfinite(rmsVals)));
end
end

function ac = localAutocorr(res, maxLag)
res = res(:) - mean(res);
ac = zeros(maxLag+1,1);
den = max(sum(res.^2), eps);
for k = 0:maxLag
    ac(k+1) = sum(res(1:end-k).*res(1+k:end)) / den;
end
end

function tbl = localThetaTable(model)
tbl = table(model.thetaNames, model.theta, model.trueTheta, model.theta-model.trueTheta, ...
    repmat(string(model.mode), numel(model.theta), 1), ...
    'VariableNames', {'parameter','estimate','true_value','error','mode'});
end

function localPlotFit(model, opts)
f = figure('Visible','off','Color','w');
tiledlayout(f, 2, 2, 'TileSpacing','compact');
nexttile; hold on; grid on;
idx = round(linspace(1, numel(model.validation.x2dotTarget), min(3000,numel(model.validation.x2dotTarget))));
scatter(model.validation.x2dotTarget(idx), model.validation.x2dotPred(idx), 5, 'filled', 'MarkerFaceAlpha',0.25);
lims = [min(model.validation.x2dotTarget(idx)), max(model.validation.x2dotTarget(idx))];
plot(lims, lims, 'k-', 'LineWidth',1); xlabel('target x2dot'); ylabel('predicted x2dot');
title(sprintf('%s qLPV fit, val RMSE %.3g', model.mode, model.validation.rmse));
nexttile; scatter(model.validation.aux.rho(idx), model.validation.residual(idx), 5, 'filled', 'MarkerFaceAlpha',0.25); grid on;
xlabel('rho'); ylabel('residual');
nexttile; scatter(model.validation.aux.u(idx), model.validation.residual(idx), 5, 'filled', 'MarkerFaceAlpha',0.25); grid on;
xlabel('u'); ylabel('residual');
nexttile; stem(0:numel(model.residualAutocorr)-1, model.residualAutocorr, 'filled'); grid on;
xlabel('lag'); ylabel('autocorrelation');
util_savefig(f, fullfile(opts.figDir, ['qlpv_fit_' model.mode]));
close(f);
end
