function data = simulateOpenLoopData(opts)
%SIMULATEOPENLOOPDATA Generate reproducible open-loop nonlinear data.

if nargin < 1 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
rng(opts.seed);

if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Generating open-loop data ---\n');
fprintf('Seed=%d, train trajectories=%d, test trajectories=%d\n', ...
    opts.seed, opts.nTrain, opts.nTest);

tGrid = (0:opts.dt:opts.T).';
odeOpts = odeset('RelTol', 1e-7, 'AbsTol', 1e-9, 'MaxStep', opts.maxStep);

train = localGenerateSet(opts.nTrain, 'train', tGrid, opts, odeOpts);
test = localGenerateSet(opts.nTest, 'test', tGrid, opts, odeOpts);

data = struct();
data.train = train;
data.test = test;
data.params = opts.params;
data.options = opts;
data.created = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));

save(fullfile(opts.dataDir, 'open_loop_data.mat'), 'data');
fprintf('Saved open-loop data to %s\n', fullfile(opts.dataDir, 'open_loop_data.mat'));
end

function trajs = localGenerateSet(nTraj, setName, tGrid, opts, odeOpts)
template = struct('t', [], 'x', [], 'u', [], 'y', [], 'xdot_true', [], ...
    'rho', [], 'd', [], 'metadata', []);
trajs = repmat(template, 1, nTraj);

for k = 1:nTraj
    inputType = localInputType(k);
    uGrid = localMakeInput(tGrid, inputType, opts.inputAmplitude, k, setName);
    dGrid = localMakeDisturbance(tGrid, opts.disturbanceStd, k, setName);

    spread = 1.15;
    if strcmp(setName, 'test')
        spread = 1.25;
    end
    x0 = [spread*(2*rand - 1); 0.8*(2*rand - 1)];

    uFcn = @(tt) interp1(tGrid, uGrid, tt, 'linear', 'extrap');
    dFcn = @(tt) interp1(tGrid, dGrid, tt, 'linear', 'extrap');
    rhs = @(tt, xx) truePlantRHS(tt, xx, uFcn(tt), dFcn(tt), opts.params);

    [tSol, xSol] = ode45(rhs, tGrid, x0, odeOpts);
    if numel(tSol) ~= numel(tGrid)
        error('simulateOpenLoopData:solverStop', ...
            'ODE solver did not return the requested grid for %s trajectory %d.', setName, k);
    end

    xdotTrue = zeros(numel(tSol), 2);
    for j = 1:numel(tSol)
        xdotTrue(j, :) = truePlantRHS(tSol(j), xSol(j, :).', uGrid(j), dGrid(j), opts.params).';
    end

    y = xSol(:, 1) + opts.measurementNoiseStd * randn(size(tSol));
    rho = xSol(:, 1).^2;

    trajs(k).t = tSol;
    trajs(k).x = xSol;
    trajs(k).u = uGrid;
    trajs(k).y = y;
    trajs(k).xdot_true = xdotTrue;
    trajs(k).rho = rho;
    trajs(k).d = dGrid;
    trajs(k).metadata = struct('set', setName, 'index', k, ...
        'inputType', inputType, 'x0', x0, 'dt', opts.dt, 'T', opts.T);
end
end

function inputType = localInputType(k)
types = {'multisine', 'chirp', 'prbs', 'filtered_random'};
inputType = types{mod(k-1, numel(types)) + 1};
end

function u = localMakeInput(t, inputType, amp, k, setName)
T = t(end) - t(1);
phase = 0.37*k;
switch inputType
    case 'multisine'
        freqs = [0.18, 0.43, 0.91, 1.35] * (1 + 0.03*k);
        u = zeros(size(t));
        for i = 1:numel(freqs)
            u = u + sin(2*pi*freqs(i)*t + phase*i);
        end
        u = amp * u / max(1, max(abs(u)));
    case 'chirp'
        f0 = 0.08 + 0.01*k;
        f1 = 1.35 + 0.05*strcmp(setName, 'test');
        beta = (f1 - f0) / max(T, eps);
        u = amp * sin(2*pi*(f0*t + 0.5*beta*t.^2) + phase);
    case 'prbs'
        holdTime = 0.35 + 0.03*mod(k, 4);
        nHold = max(1, round(holdTime / max(t(2)-t(1), eps)));
        nBlocks = ceil(numel(t) / nHold);
        vals = amp * (2*(rand(nBlocks, 1) > 0.5) - 1);
        u = repelem(vals, nHold);
        u = u(1:numel(t));
    otherwise
        white = randn(size(t));
        alpha = 0.96 - 0.02*strcmp(setName, 'test');
        u = filter(1-alpha, [1, -alpha], white);
        u = amp * u / max(1, max(abs(u)));
end

% Smooth the first few samples to avoid impulse-like initial accelerations.
ramp = min(1, t / max(0.5, 5*(t(2)-t(1))));
u = u(:) .* ramp(:);
end

function d = localMakeDisturbance(t, sigma, k, setName)
if sigma <= 0
    d = zeros(size(t));
    return;
end
white = randn(size(t));
alpha = 0.985 - 0.01*strcmp(setName, 'test');
d = sigma * filter(1-alpha, [1, -alpha], white);
d = d + 0.25*sigma*sin(2*pi*(0.11+0.01*k)*t);
d = d(:);
end

function opts = localDefaults(opts)
defaults = struct();
defaults.seed = 1;
defaults.nTrain = 8;
defaults.nTest = 4;
defaults.T = 18;
defaults.dt = 0.015;
defaults.maxStep = 0.03;
defaults.inputAmplitude = 3.2;
defaults.measurementNoiseStd = 0.002;
defaults.disturbanceStd = 0.03;
defaults.useTrueDerivatives = true;
defaults.dataDir = fullfile(pwd, 'results', 'data');
defaults.params = struct('m', 1.0, 'k0', 1.0, 'k3', 3.0, ...
    'c', 0.25, 'b', 1.0, 'umax', 8, 'applySaturation', false);

fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
opts.params = localMergeStruct(defaults.params, opts.params);
end

function s = localMergeStruct(defaults, s)
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(s, fields{i}) || isempty(s.(fields{i}))
        s.(fields{i}) = defaults.(fields{i});
    end
end
end
