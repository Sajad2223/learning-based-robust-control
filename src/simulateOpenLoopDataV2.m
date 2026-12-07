function data = simulateOpenLoopDataV2(cfgMode, cfg)
%SIMULATEOPENLOOPDATAV2 Independent train/validation/test nonlinear data.

if nargin < 2 || isempty(cfg)
    cfg = makeConfigV2('fast');
end
opts = cfgMode;
opts.dataDir = cfg.dataDir;
opts.figDir = cfg.figDir;
opts.tableDir = cfg.tableDir;
opts.params = localMergeStruct(cfg.params, opts.params);

fprintf('\n--- Generating v2 open-loop data (%s) ---\n', opts.mode);
if ~exist(opts.dataDir, 'dir'), mkdir(opts.dataDir); end
if ~exist(opts.tableDir, 'dir'), mkdir(opts.tableDir); end

sets = {'train','validation','test'};
nSet = [opts.nTrain, opts.nValidation, opts.nTest];
seedSet = [opts.seed + 11, opts.seed + 101, opts.seed + 1001];

for s = 1:numel(sets)
    rng(seedSet(s));
    data.(sets{s}) = localGenerateSet(nSet(s), sets{s}, seedSet(s), opts);
end
data.mode = opts.mode;
data.params = opts.params;
data.options = opts;
data.coverage = localCoverage(data);
data.created = char(datetime('now'));

outFile = fullfile(opts.dataDir, ['data_' opts.mode '.mat']);
save(outFile, 'data', '-v7.3');
writetable(localCoverageTable(data.coverage), ...
    fullfile(opts.tableDir, ['data_coverage_' opts.mode '.csv']));
localPlotCoverage(data, opts);
fprintf('Saved %s data to %s\n', opts.mode, outFile);
end

function trajs = localGenerateSet(nTraj, setName, seed, opts)
tGrid = (0:opts.dt:opts.T).';
odeOpts = odeset('RelTol', 1e-7, 'AbsTol', 1e-9, 'MaxStep', opts.maxStep);
template = struct('t', [], 'x', [], 'x_meas', [], 'u', [], 'u_cmd', [], ...
    'y', [], 'xdot_true', [], 'xdot_est', [], 'rho', [], 'd', [], 'metadata', []);
trajs = repmat(template, 1, nTraj);
for k = 1:nTraj
    inputType = localInputType(k, setName);
    uCmd = localInput(tGrid, inputType, opts.inputAmplitude, seed, k, setName);
    d = localDisturbance(tGrid, opts.disturbanceStd, seed, k, setName);
    x0 = localInitialCondition(setName, k);

    if opts.includeActuatorLag
        z0 = [x0; uCmd(1)];
        rhs = @(tt, zz) localLagRHS(tt, zz, tGrid, uCmd, d, opts);
        [tSol, zSol] = ode45(rhs, tGrid, z0, odeOpts);
        x = zSol(:, 1:2);
        uPlant = zSol(:, 3);
    else
        rhs = @(tt, xx) localPlantRHSWithMismatch(tt, xx, interp1(tGrid, uCmd, tt, 'linear', 'extrap'), ...
            interp1(tGrid, d, tt, 'linear', 'extrap'), opts);
        [tSol, x] = ode45(rhs, tGrid, x0, odeOpts);
        uPlant = uCmd;
    end

    xdotTrue = zeros(numel(tSol), 2);
    for j = 1:numel(tSol)
        xdotTrue(j, :) = localPlantRHSWithMismatch(tSol(j), x(j, :).', uPlant(j), d(j), opts).';
    end

    y = x(:, 1) + opts.measurementNoiseStd * randn(size(tSol));
    xMeas = [y, x(:, 2) + opts.velocityNoiseStd * randn(size(tSol))];

    trajs(k).t = tSol;
    trajs(k).x = x;
    trajs(k).x_meas = xMeas;
    trajs(k).u = uPlant(:);
    trajs(k).u_cmd = uCmd(:);
    trajs(k).y = y;
    trajs(k).xdot_true = xdotTrue;
    trajs(k).xdot_est = [];
    trajs(k).rho = xMeas(:, 1).^2;
    trajs(k).d = d(:);
    trajs(k).metadata = struct('set', setName, 'index', k, 'inputType', inputType, ...
        'x0', x0, 'seed', seed, 'includeActuatorLag', opts.includeActuatorLag);
end
end

function dz = localLagRHS(tt, z, tGrid, uCmd, dGrid, opts)
x = z(1:2);
uAct = z(3);
uc = interp1(tGrid, uCmd, tt, 'linear', 'extrap');
d = interp1(tGrid, dGrid, tt, 'linear', 'extrap');
xdot = localPlantRHSWithMismatch(tt, x, uAct, d, opts);
dz = [xdot; (uc - uAct) / opts.actuatorTau];
end

function xdot = localPlantRHSWithMismatch(t, x, u, d, opts)
xdot = truePlantRHS(t, x, u, d, opts.params);
if opts.frictionCoeff > 0
    xdot(2) = xdot(2) - opts.frictionCoeff * abs(x(2)) * x(2);
end
end

function inputType = localInputType(k, setName)
types = {'multisine','chirp','prbs','filtered_random','burst_multisine'};
offset = double(sum(char(setName)));
inputType = types{mod(k + offset - 1, numel(types)) + 1};
end

function u = localInput(t, inputType, amp, seed, k, setName)
rng(seed + 37*k + double(sum(char(setName))));
T = max(t(end), eps);
switch inputType
    case 'multisine'
        nf = 4 + randi(3);
        freqs = sort(0.08 + 1.55*rand(nf, 1));
        phases = 2*pi*rand(nf, 1);
        u = zeros(size(t));
        for i = 1:nf
            u = u + sin(2*pi*freqs(i)*t + phases(i));
        end
        u = amp * u / max(abs(u));
    case 'chirp'
        f0 = 0.05 + 0.08*rand;
        f1 = 0.9 + 0.9*rand;
        beta = (f1 - f0) / T;
        u = amp * sin(2*pi*(f0*t + 0.5*beta*t.^2) + 2*pi*rand);
    case 'prbs'
        holdTime = 0.18 + 0.45*rand;
        nHold = max(2, round(holdTime / (t(2)-t(1))));
        vals = amp * (2*(rand(ceil(numel(t)/nHold), 1) > 0.5) - 1);
        u = repelem(vals, nHold);
        u = u(1:numel(t));
    case 'burst_multisine'
        carrier = localInput(t, 'multisine', amp, seed+5, k+13, setName);
        gate = 0.35 + 0.65*(sin(2*pi*(0.07+0.04*rand)*t + 2*pi*rand) > -0.2);
        u = carrier .* gate;
    otherwise
        white = randn(size(t));
        alpha = 0.90 + 0.08*rand;
        u = filter(1-alpha, [1, -alpha], white);
        u = amp * u / max(1, max(abs(u)));
end
ampJitter = 0.65 + 0.55*rand;
u = ampJitter * u(:);
ramp = min(1, t / 0.45);
u = u .* ramp(:);
end

function d = localDisturbance(t, sigma, seed, k, setName)
rng(seed + 900 + k + double(sum(char(setName))));
if sigma <= 0
    d = zeros(size(t));
    return;
end
white = randn(size(t));
alpha = 0.965 + 0.02*rand;
d = sigma * filter(1-alpha, [1, -alpha], white);
d = d + 0.35*sigma*sin(2*pi*(0.08+0.2*rand)*t + 2*pi*rand);
d = d(:);
end

function x0 = localInitialCondition(setName, k)
switch setName
    case 'train'
        scale = [1.0; 0.8];
    case 'validation'
        scale = [1.1; 0.9];
    otherwise
        scale = [1.2; 1.0];
end
rng(7000 + k + double(sum(char(setName))));
x0 = scale .* (2*rand(2,1)-1);
end

function coverage = localCoverage(data)
sets = {'train','validation','test'};
for s = 1:numel(sets)
    tr = data.(sets{s});
    x1 = []; x2 = []; u = []; rho = [];
    for k = 1:numel(tr)
        x1 = [x1; tr(k).x_meas(:,1)]; %#ok<AGROW>
        x2 = [x2; tr(k).x_meas(:,2)]; %#ok<AGROW>
        u = [u; tr(k).u(:)]; %#ok<AGROW>
        rho = [rho; tr(k).rho(:)]; %#ok<AGROW>
    end
    coverage.(sets{s}) = struct('x1Min', min(x1), 'x1Max', max(x1), ...
        'x2Min', min(x2), 'x2Max', max(x2), 'uMin', min(u), 'uMax', max(u), ...
        'rhoMin', min(rho), 'rhoMax', max(rho), 'nSamples', numel(rho));
end
trainMax = coverage.train.rhoMax;
for s = 2:numel(sets)
    tr = data.(sets{s});
    rho = vertcat(tr.rho);
    coverage.(sets{s}).fracOutsideTrainRho = mean(rho > trainMax);
end
coverage.train.fracOutsideTrainRho = 0;
end

function tbl = localCoverageTable(c)
sets = {'train';'validation';'test'};
rows = repmat(struct(), numel(sets), 1);
for i = 1:numel(sets)
    r = c.(sets{i});
    rows(i).set = string(sets{i});
    rows(i).x1_min = r.x1Min; rows(i).x1_max = r.x1Max;
    rows(i).x2_min = r.x2Min; rows(i).x2_max = r.x2Max;
    rows(i).u_min = r.uMin; rows(i).u_max = r.uMax;
    rows(i).rho_min = r.rhoMin; rows(i).rho_max = r.rhoMax;
    rows(i).n_samples = r.nSamples;
    rows(i).frac_outside_train_rho = r.fracOutsideTrainRho;
end
tbl = struct2table(rows);
end

function localPlotCoverage(data, opts)
sets = {'train','validation','test'};
colors = lines(3);
f = figure('Visible','off','Color','w');
tiledlayout(f, 2, 2, 'TileSpacing','compact');
nexttile; hold on; grid on; title(['Data coverage: ' opts.mode]);
for s = 1:3
    [rho,x2,u,x1] = localStack(data.(sets{s})); %#ok<ASGLU>
    scatter(rho, x2, 5, colors(s,:), 'filled', 'MarkerFaceAlpha', 0.25);
end
xlabel('rho'); ylabel('x2'); legend(sets, 'Location','best');
nexttile; hold on; grid on;
for s = 1:3
    [rho,~,u] = localStack(data.(sets{s}));
    scatter(rho, u, 5, colors(s,:), 'filled', 'MarkerFaceAlpha', 0.25);
end
xlabel('rho'); ylabel('u');
nexttile; hold on; grid on;
for s = 1:3
    [~,~,~,x1] = localStack(data.(sets{s}));
    histogram(x1, 30, 'DisplayStyle','stairs', 'EdgeColor', colors(s,:));
end
xlabel('x1'); ylabel('count');
nexttile; hold on; grid on;
for s = 1:3
    [rho] = localStack(data.(sets{s}));
    histogram(rho, 30, 'DisplayStyle','stairs', 'EdgeColor', colors(s,:));
end
xlabel('rho'); ylabel('count');
util_savefig(f, fullfile(opts.figDir, ['data_coverage_' opts.mode]));
close(f);
end

function [rho,x2,u,x1] = localStack(trajs)
rho = []; x2 = []; u = []; x1 = [];
for k = 1:numel(trajs)
    rho = [rho; trajs(k).rho(:)]; %#ok<AGROW>
    x2 = [x2; trajs(k).x_meas(:,2)]; %#ok<AGROW>
    u = [u; trajs(k).u(:)]; %#ok<AGROW>
    x1 = [x1; trajs(k).x_meas(:,1)]; %#ok<AGROW>
end
end

function s = localMergeStruct(defaults, s)
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(s, fields{i}) || isempty(s.(fields{i}))
        s.(fields{i}) = defaults.(fields{i});
    end
end
end
