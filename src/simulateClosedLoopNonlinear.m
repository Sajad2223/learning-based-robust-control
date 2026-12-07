function simResults = simulateClosedLoopNonlinear(Kbank, baselines, plants, opts)
%SIMULATECLOSEDLOOPNONLINEAR Run nonlinear closed-loop comparison scenarios.

if nargin < 4 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Simulating original nonlinear plant in closed loop ---\n');

controllers = localControllerCases(Kbank, baselines);
scenarios = localScenarios(opts, plants);

records = repmat(localEmptyRecord(), 0, 1);
metricRows = repmat(localEmptyMetric(), 0, 1);

for sidx = 1:numel(scenarios)
    sc = scenarios(sidx);
    fprintf('Scenario: %s\n', sc.name);
    for cidx = 1:numel(controllers)
        cc = controllers(cidx);
        fprintf('  controller: %s\n', cc.name);
        [rec, met] = localRunOne(sc, cc, plants, opts);
        records(end+1, 1) = rec; %#ok<AGROW>
        metricRows(end+1, 1) = met; %#ok<AGROW>
        fprintf('    RMS e=%.4g, RMS u=%.4g, stable=%d, sat=%.3f\n', ...
            met.rms_tracking_error, met.rms_control, met.stable, met.saturation_fraction);
    end
end

metrics = struct2table(metricRows);
simResults = struct();
simResults.records = records;
simResults.metrics = metrics;
simResults.controllers = controllers;
simResults.scenarios = scenarios;
simResults.options = opts;

save(fullfile(opts.dataDir, 'closed_loop_results.mat'), 'simResults');
writetable(metrics, fullfile(opts.dataDir, 'closed_loop_metrics.csv'));
end

function cases = localControllerCases(Kbank, baselines)
cases = repmat(struct('name', '', 'mode', '', 'controllers', [], 'rhoGrid', [], 'method', ''), 1, 1+numel(baselines.controllers));

cases(1).name = 'scheduled_mu_bank';
cases(1).mode = 'bank';
cases(1).controllers = Kbank.controllers;
cases(1).rhoGrid = Kbank.rhoGrid;
cases(1).method = strjoin(unique(string({Kbank.controllers.method}), 'stable'), '+');

for i = 1:numel(baselines.controllers)
    b = baselines.controllers(i);
    cases(i+1).name = b.name;
    cases(i+1).mode = 'fixed';
    cases(i+1).controllers = b;
    cases(i+1).rhoGrid = [];
    cases(i+1).method = b.method;
end
end

function scenarios = localScenarios(opts, plants)
p = plants.params;
pert = p;
rel = min(0.18, max(0.04, median(plants.uncertainty.relRadius)));
pert.k0 = p.k0 * (1 + rel);
pert.k3 = p.k3 * (1 - rel);
pert.c = p.c * (1 - 0.5*rel);
pert.b = p.b * (1 - rel);

scenarios = repmat(struct('name', '', 'T', opts.T, 'x0', [], ...
    'reference', [], 'disturbance', [], 'params', p), 1, 4);
scenarios(1).name = 'regulation_nonzero_x0';
scenarios(1).x0 = [0.95; -0.15];
scenarios(1).reference = @(t) 0*t;
scenarios(1).disturbance = @(t) 0.04*sin(0.8*t);

scenarios(2).name = 'step_tracking';
scenarios(2).x0 = [0; 0];
scenarios(2).reference = @(t) 0.55*(t >= 1.0);
scenarios(2).disturbance = @(t) 0.02*sin(1.7*t);

scenarios(3).name = 'sine_tracking';
scenarios(3).T = max(opts.T, 16);
scenarios(3).x0 = [0.1; 0];
scenarios(3).reference = @(t) 0.45*sin(0.65*t);
scenarios(3).disturbance = @(t) 0.03*sin(1.1*t + 0.2);

scenarios(4).name = 'perturbed_plant_random_x0';
scenarios(4).x0 = [-0.65; 0.35];
scenarios(4).reference = @(t) 0.35*(t >= 0.8) - 0.2*(t >= 7.0);
scenarios(4).disturbance = @(t) 0.04*sin(1.3*t) + 0.015*sin(3.4*t);
scenarios(4).params = pert;
end

function [rec, met] = localRunOne(sc, cc, plants, opts)
ctx = struct();
ctx.mode = cc.mode;
ctx.controllers = cc.controllers;
ctx.rhoGrid = cc.rhoGrid;
ctx.reference = sc.reference;
ctx.disturbance = sc.disturbance;
ctx.params = sc.params;
ctx.umax = opts.umax;

z0 = [sc.x0(:); localControllerInitialState(cc.controllers)];
tGrid = (0:opts.dt:sc.T).';
odeOpts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', 0.03, ...
    'Events', @(t, z) localBlowupEvent(t, z));

stable = true;
solverMessage = "";
try
    [t, z, te] = ode45(@(t, z) controllerBankRHS(t, z, ctx), tGrid, z0, odeOpts);
    if ~isempty(te) || t(end) < 0.995*sc.T
        stable = false;
        solverMessage = "blowup event or early termination";
    end
catch ME
    stable = false;
    solverMessage = string(ME.message);
    t = tGrid(1);
    z = z0.';
end

sig = localEvaluateSignals(t, z, ctx);
if any(~isfinite(z(:))) || max(abs(z(:, 1:2)), [], 'all') > 20
    stable = false;
end

e = sig.r - sig.y;
u = sig.u;
met = localEmptyMetric();
met.scenario = string(sc.name);
met.controller = string(cc.name);
met.method = string(cc.method);
met.rms_tracking_error = sqrt(mean(e.^2));
met.max_abs_tracking_error = max(abs(e));
met.rms_control = sqrt(mean(u.^2));
met.max_abs_control = max(abs(u));
met.settling_time = localSettlingTime(t, e, sc.T);
met.saturation_fraction = mean(abs(sig.uRaw) >= opts.umax);
met.stable = stable;
met.final_time = t(end);

rec = struct();
rec.scenario = sc.name;
rec.controller = cc.name;
rec.method = cc.method;
rec.t = t;
rec.z = z;
rec.x = z(:, 1:2);
rec.signals = sig;
rec.metrics = met;
rec.stable = stable;
rec.solverMessage = char(solverMessage);
rec.plantParams = sc.params;
rec.rhoGrid = plants.rhoGrid;
end

function zc0 = localControllerInitialState(controllers)
zc0 = [];
for i = 1:numel(controllers)
    nx = controllers(i).data.nx;
    zc0 = [zc0; zeros(nx, 1)]; %#ok<AGROW>
end
end

function sig = localEvaluateSignals(t, z, ctx)
n = numel(t);
y = zeros(n, 1);
rho = zeros(n, 1);
r = zeros(n, 1);
e = zeros(n, 1);
uRaw = zeros(n, 1);
u = zeros(n, 1);
d = zeros(n, 1);
for k = 1:n
    [~, sk] = controllerBankRHS(t(k), z(k, :).', ctx);
    y(k) = sk.y;
    rho(k) = sk.rho;
    r(k) = sk.r;
    e(k) = sk.e;
    uRaw(k) = sk.uRaw;
    u(k) = sk.u;
    d(k) = sk.d;
end
sig = struct('y', y, 'rho', rho, 'r', r, 'e', e, ...
    'uRaw', uRaw, 'u', u, 'd', d);
end

function ts = localSettlingTime(t, e, T)
tol = max(0.03, 0.05*max(abs(e)));
idx = find(abs(e) > tol, 1, 'last');
if isempty(idx)
    ts = 0;
elseif idx == numel(t)
    ts = T;
else
    ts = t(idx+1);
end
end

function [value, isterminal, direction] = localBlowupEvent(~, z)
value = 20 - max(abs(z(1:2)));
isterminal = 1;
direction = -1;
end

function met = localEmptyMetric()
met = struct('scenario', "", 'controller', "", 'method', "", ...
    'rms_tracking_error', NaN, 'max_abs_tracking_error', NaN, ...
    'rms_control', NaN, 'max_abs_control', NaN, ...
    'settling_time', NaN, 'saturation_fraction', NaN, ...
    'stable', false, 'final_time', NaN);
end

function rec = localEmptyRecord()
rec = struct('scenario', '', 'controller', '', 'method', '', ...
    't', [], 'z', [], 'x', [], 'signals', [], 'metrics', [], ...
    'stable', false, 'solverMessage', '', 'plantParams', [], 'rhoGrid', []);
end

function opts = localDefaults(opts)
defaults = struct('T', 14, 'dt', 0.01, 'umax', 8, ...
    'dataDir', fullfile(pwd, 'results', 'data'));
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end
