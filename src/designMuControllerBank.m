function Kbank = designMuControllerBank(plants, weights, opts)
%DESIGNMUCONTROLLERBANK Design local robust controllers and bank them.

if nargin < 3 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Designing gridded controller bank ---\n');

nGrid = numel(plants.rhoGrid);
controllers = repmat(localEmptyController(), 1, nGrid);

for i = 1:nGrid
    rho = plants.rhoGrid(i);
    fprintf('Controller %d/%d at rho=%.4g\n', i, nGrid, rho);
    [controllers(i), msg] = localDesignOne(plants.local(i), weights, opts, rho);
    fprintf('  selected %s (%s), order=%d, stable=%d\n', ...
        controllers(i).method, msg, controllers(i).order, controllers(i).stable);
end

Kbank = struct();
Kbank.rhoGrid = plants.rhoGrid;
Kbank.controllers = controllers;
Kbank.type = 'learned uncertain qLPV model + gridded gain-scheduled mu-controller bank';
Kbank.notes = ['All local controllers receive the same tracking error. ', ...
    'Their outputs are blended by piecewise-linear interpolation weights in rho=x1^2.'];
Kbank.summary = localControllerTable(controllers, plants.rhoGrid);
Kbank.options = opts;

save(fullfile(opts.dataDir, 'Kbank.mat'), 'Kbank');
writetable(Kbank.summary, fullfile(opts.dataDir, 'Kbank_summary.csv'));
end

function [ctrl, msg] = localDesignOne(localPlant, weights, opts, rho)
ctrl = localEmptyController();
ctrl.rho = rho;
messages = strings(0, 1);

if opts.tryMusyn && localHasFunction('musyn') && localHasFunction('augw') ...
        && ~isempty(localPlant.G_unc)
    for widx = 1:numel(weights.candidates)
        try
            P = augw(localPlant.G_unc, weights.candidates(widx).Wp, weights.candidates(widx).Wu, []);
            mopts = localMusynOptions(opts.maxIter);
            [K, CLperf, info] = musyn(P, 1, 1, mopts);
            perf = localExtractPerf(CLperf, info);
            K = localCleanController(K);
            [K, signNote] = localChooseFeedbackSign(K, localPlant.G_nom);
            ctrl = localFinalizeController(K, 'musyn', weights.candidates(widx).label, ...
                widx, perf, true, info, [messages; "musyn succeeded"; signNote]);
            msg = weights.candidates(widx).label;
            return;
        catch ME
            messages(end+1, 1) = "musyn/" + weights.candidates(widx).label + ": " + string(ME.message); %#ok<AGROW>
        end
    end
else
    messages(end+1, 1) = "musyn unavailable or uncertain plant unavailable";
end

if opts.tryHinf && localHasFunction('hinfsyn') && localHasFunction('augw') ...
        && ~isempty(localPlant.G_nom)
    for widx = 1:numel(weights.candidates)
        try
            P = augw(localPlant.G_nom, weights.candidates(widx).Wp, weights.candidates(widx).Wu, []);
            [K, ~, gamma] = localHinfsyn(P);
            K = localCleanController(K);
            [K, signNote] = localChooseFeedbackSign(K, localPlant.G_nom);
            ctrl = localFinalizeController(K, 'hinfsyn_fallback', weights.candidates(widx).label, ...
                widx, gamma, false, struct(), [messages; "hinfsyn succeeded"; signNote]);
            msg = weights.candidates(widx).label;
            return;
        catch ME
            messages(end+1, 1) = "hinfsyn/" + weights.candidates(widx).label + ": " + string(ME.message); %#ok<AGROW>
        end
    end
else
    messages(end+1, 1) = "hinfsyn unavailable";
end

[K, data] = localManualPID(rho);
if ~isempty(localPlant.G_nom)
    [K, signNote] = localChooseFeedbackSign(K, localPlant.G_nom);
    data = localControllerData(K);
else
    signNote = "manual PID sign not checked without ss plant";
end
ctrl = localFinalizeController(K, 'manual_pid_fallback', 'none', NaN, NaN, false, ...
    struct(), [messages; "manual filtered PID fallback"; signNote]);
ctrl.data = data;
msg = 'manual PID fallback';
end

function opts = localMusynOptions(maxIter)
try
    opts = musynOptions('Display', 'short', 'MaxIter', maxIter, 'MixedMU', 'on');
catch
    opts = musynOptions;
    try, opts.Display = 'short'; catch, end
    try, opts.MaxIter = maxIter; catch, end
    try, opts.MixedMU = 'on'; catch, end
end
end

function [K, CL, gamma] = localHinfsyn(P)
try
    hopts = hinfsynOptions('Display', 'off');
    [K, CL, gamma] = hinfsyn(P, 1, 1, hopts);
catch
    [K, CL, gamma] = hinfsyn(P, 1, 1);
end
end

function perf = localExtractPerf(CLperf, info)
perf = NaN;
try
    if isnumeric(CLperf) && ~isempty(CLperf) && isfinite(CLperf(1))
        perf = CLperf(1);
        return;
    end
    if isstruct(info) && isfield(info, 'PeakMu')
        vals = [info.PeakMu];
        perf = min(vals(isfinite(vals)));
    elseif isstruct(info) && isfield(info, 'PeakMU')
        vals = [info.PeakMU];
        perf = min(vals(isfinite(vals)));
    elseif isstruct(info) && isfield(info, 'gamma')
        vals = [info.gamma];
        perf = min(vals(isfinite(vals)));
    end
catch
    perf = NaN;
end
end

function K = localCleanController(K)
if exist('ss', 'file') == 2
    K = ss(K);
    try
        K = minreal(K, [], false);
    catch
    end
end
end

function [Kbest, note] = localChooseFeedbackSign(K, G)
Kbest = K;
note = "feedback sign unchecked";
if isempty(G) || exist('feedback', 'file') ~= 2 || exist('isstable', 'file') ~= 2
    return;
end
try
    stablePos = isstable(feedback(G*K, 1));
catch
    stablePos = false;
end
try
    stableNeg = isstable(feedback(G*(-K), 1));
catch
    stableNeg = false;
end
if stablePos
    note = "positive error sign stable";
elseif stableNeg
    Kbest = -K;
    note = "controller sign flipped for negative-feedback stability";
else
    note = "neither sign passed nominal feedback stability check";
end
end

function ctrl = localFinalizeController(K, method, weightLabel, weightIndex, perf, robustAttempted, info, messages)
ctrl = localEmptyController();
ctrl.K = K;
ctrl.data = localControllerData(K);
ctrl.method = method;
ctrl.weightLabel = char(weightLabel);
ctrl.weightIndex = weightIndex;
ctrl.CLperf = perf;
ctrl.robustAttempted = robustAttempted;
ctrl.info = info;
ctrl.messages = cellstr(messages);
ctrl.order = ctrl.data.nx;
ctrl.stable = localControllerStable(K);
end

function tfStable = localControllerStable(K)
tfStable = true;
if exist('isstable', 'file') == 2
    try
        tfStable = isstable(K);
    catch
        tfStable = true;
    end
end
end

function data = localControllerData(K)
if isstruct(K) && all(isfield(K, {'A','B','C','D'}))
    data = K;
    data.nx = size(K.A, 1);
    return;
end
if isnumeric(K)
    data = struct('A', zeros(0), 'B', zeros(0, 1), 'C', zeros(1, 0), ...
        'D', K, 'nx', 0);
    return;
end
[A, B, C, D] = ssdata(ss(K));
data = struct('A', A, 'B', B, 'C', C, 'D', D, 'nx', size(A, 1));
end

function [K, data] = localManualPID(rho)
Kp = 7.0 + 1.4*rho;
Ki = 0.9;
Kd = 1.2;
N = 8.0;
A = [0, 0; 0, -N];
B = [1; N];
C = [Ki, -Kd*N];
D = Kp + Kd*N;
data = struct('A', A, 'B', B, 'C', C, 'D', D, 'nx', 2);
if exist('ss', 'file') == 2
    K = ss(A, B, C, D);
else
    K = data;
end
end

function ctrl = localEmptyController()
ctrl = struct('rho', NaN, 'K', [], 'data', [], 'method', '', ...
    'weightLabel', '', 'weightIndex', NaN, 'CLperf', NaN, ...
    'robustAttempted', false, 'info', [], 'messages', {{}}, ...
    'order', NaN, 'stable', false);
end

function tbl = localControllerTable(controllers, rhoGrid)
n = numel(controllers);
rho = rhoGrid(:);
method = strings(n, 1);
weight = strings(n, 1);
order = zeros(n, 1);
CLperf = NaN(n, 1);
stable = false(n, 1);
for i = 1:n
    method(i) = string(controllers(i).method);
    weight(i) = string(controllers(i).weightLabel);
    order(i) = controllers(i).order;
    CLperf(i) = controllers(i).CLperf;
    stable(i) = controllers(i).stable;
end
tbl = table(rho, method, weight, order, CLperf, stable, ...
    'VariableNames', {'rho', 'method', 'weight', 'controller_order', 'CLperf', 'controller_stable'});
end

function opts = localDefaults(opts)
defaults = struct('tryMusyn', true, 'tryHinf', true, 'maxIter', 6, ...
    'dataDir', fullfile(pwd, 'results', 'data'));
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
