function baselines = designBaselines(plants, weights, Kbank, opts)
%DESIGNBASELINES Build nominal Hinf, fixed robust/LTI mu, and PID baselines.

if nargin < 4 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Designing baseline controllers ---\n');

midIdx = ceil(numel(plants.local) / 2);
midPlant = plants.local(midIdx);
baselineList = repmat(localEmptyBaseline(), 1, 3);

baselineList(1) = localNominalHinf(midPlant, weights, opts);
baselineList(2) = localRobustLtiMu(plants, weights, Kbank, opts);
baselineList(3) = localPidBaseline(midPlant, plants.rhoGrid(midIdx));

baselines = struct();
baselines.controllers = baselineList;
baselines.summary = localBaselineTable(baselineList);
baselines.notes = ['Baselines are fixed LTI controllers. The robust LTI mu baseline ', ...
    'uses rho as an uncertain real parameter when musyn succeeds; otherwise it ', ...
    'falls back to the middle scheduled-bank controller.'];
baselines.options = opts;

save(fullfile(opts.dataDir, 'baselines.mat'), 'baselines');
writetable(baselines.summary, fullfile(opts.dataDir, 'baseline_summary.csv'));
end

function base = localNominalHinf(localPlant, weights, opts)
base = localEmptyBaseline();
base.name = 'nominal_hinf_midrho';
messages = strings(0, 1);

if opts.tryHinf && localHasFunction('hinfsyn') && localHasFunction('augw') ...
        && ~isempty(localPlant.G_nom)
    for widx = 1:numel(weights.candidates)
        try
            P = augw(localPlant.G_nom, weights.candidates(widx).Wp, weights.candidates(widx).Wu, []);
            [K, ~, gamma] = localHinfsyn(P);
            K = localCleanController(K);
            [K, signNote] = localChooseFeedbackSign(K, localPlant.G_nom);
            base = localFinalizeBaseline(base.name, K, 'hinfsyn', ...
                weights.candidates(widx).label, gamma, [messages; "hinfsyn succeeded"; signNote]);
            fprintf('  nominal Hinf baseline: %s, gamma=%.4g\n', weights.candidates(widx).label, gamma);
            return;
        catch ME
            messages(end+1, 1) = "hinfsyn/" + weights.candidates(widx).label + ": " + string(ME.message); %#ok<AGROW>
        end
    end
else
    messages(end+1, 1) = "hinfsyn unavailable";
end

[K, data] = localManualPID(localPlant.rho);
if ~isempty(localPlant.G_nom)
    [K, signNote] = localChooseFeedbackSign(K, localPlant.G_nom);
    data = localControllerData(K);
else
    signNote = "manual PID sign not checked";
end
base = localFinalizeBaseline(base.name, K, 'manual_pid_fallback', 'none', NaN, ...
    [messages; "manual PID fallback"; signNote]);
base.data = data;
fprintf('  nominal Hinf baseline used manual PID fallback.\n');
end

function base = localRobustLtiMu(plants, weights, Kbank, opts)
base = localEmptyBaseline();
base.name = 'single_robust_lti_mu';
messages = strings(0, 1);
rhoGrid = plants.rhoGrid(:);
rhoMid = mean([rhoGrid(1), rhoGrid(end)]);

if opts.tryMusyn && localHasFunction('musyn') && localHasFunction('augw') ...
        && localHasFunction('ureal') && localHasFunction('ss')
    try
        rho = ureal('rho', rhoMid, 'Range', [rhoGrid(1), rhoGrid(end)]);
        th = plants.thetaNominal(:);
        rad = plants.thetaRadius(:);
        th1 = ureal('rho_th1', th(1), 'Range', sort([th(1)-rad(1), th(1)+rad(1)]));
        th2 = ureal('rho_th2', th(2), 'Range', sort([th(2)-rad(2), th(2)+rad(2)]));
        th3 = ureal('rho_th3', th(3), 'Range', sort([th(3)-rad(3), th(3)+rad(3)]));
        th4 = ureal('rho_th4', th(4), 'Range', sort([th(4)-rad(4), th(4)+rad(4)]));
        Gunc = ss([0, 1; th1 + th2*rho, th3], [0; th4], [1, 0], 0);

        for widx = 1:numel(weights.candidates)
            try
                P = augw(Gunc, weights.candidates(widx).Wp, weights.candidates(widx).Wu, []);
                [K, CLperf, info] = musyn(P, 1, 1, localMusynOptions(opts.maxIter));
                perf = localExtractPerf(CLperf, info);
                K = localCleanController(K);
                midPlant = plants.local(ceil(numel(plants.local)/2));
                [K, signNote] = localChooseFeedbackSign(K, midPlant.G_nom);
                base = localFinalizeBaseline(base.name, K, 'single_uncertain_rho_musyn', ...
                    weights.candidates(widx).label, perf, [messages; "musyn succeeded"; signNote]);
                fprintf('  robust LTI mu baseline: %s, perf=%.4g\n', weights.candidates(widx).label, perf);
                return;
            catch ME
                messages(end+1, 1) = "single musyn/" + weights.candidates(widx).label + ": " + string(ME.message); %#ok<AGROW>
            end
        end
    catch ME
        messages(end+1, 1) = "uncertain rho plant build failed: " + string(ME.message);
    end
else
    messages(end+1, 1) = "single robust musyn unavailable";
end

midIdx = ceil(numel(Kbank.controllers)/2);
K = Kbank.controllers(midIdx).K;
base = localFinalizeBaseline(base.name, K, 'middle_bank_controller_fallback', ...
    Kbank.controllers(midIdx).weightLabel, Kbank.controllers(midIdx).CLperf, ...
    [messages; "using middle controller from scheduled bank"]);
fprintf('  robust LTI mu baseline used middle-bank fallback.\n');
end

function base = localPidBaseline(localPlant, rho)
base = localEmptyBaseline();
base.name = 'classical_pid';
messages = strings(0, 1);

if localHasFunction('pidtune') && ~isempty(localPlant.G_nom)
    try
        K = pidtune(localPlant.G_nom, 'PIDF');
        K = localCleanController(K);
        [K, signNote] = localChooseFeedbackSign(K, localPlant.G_nom);
        base = localFinalizeBaseline(base.name, K, 'pidtune', 'none', NaN, ...
            [messages; "pidtune succeeded"; signNote]);
        fprintf('  PID baseline: pidtune\n');
        return;
    catch ME
        messages(end+1, 1) = "pidtune failed: " + string(ME.message);
    end
else
    messages(end+1, 1) = "pidtune unavailable";
end

[K, data] = localManualPID(rho);
if ~isempty(localPlant.G_nom)
    [K, signNote] = localChooseFeedbackSign(K, localPlant.G_nom);
    data = localControllerData(K);
else
    signNote = "manual PID sign not checked";
end
base = localFinalizeBaseline(base.name, K, 'manual_filtered_pid', 'none', NaN, ...
    [messages; "manual filtered PID"; signNote]);
base.data = data;
fprintf('  PID baseline: manual filtered PID\n');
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

function base = localFinalizeBaseline(name, K, method, weightLabel, perf, messages)
base = localEmptyBaseline();
base.name = name;
base.K = K;
base.data = localControllerData(K);
base.method = method;
base.weightLabel = char(weightLabel);
base.CLperf = perf;
base.messages = cellstr(messages);
base.order = base.data.nx;
base.stable = localControllerStable(K);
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

function base = localEmptyBaseline()
base = struct('name', '', 'K', [], 'data', [], 'method', '', ...
    'weightLabel', '', 'CLperf', NaN, 'messages', {{}}, ...
    'order', NaN, 'stable', false);
end

function tbl = localBaselineTable(baselineList)
n = numel(baselineList);
name = strings(n, 1);
method = strings(n, 1);
weight = strings(n, 1);
order = zeros(n, 1);
CLperf = NaN(n, 1);
stable = false(n, 1);
for i = 1:n
    name(i) = string(baselineList(i).name);
    method(i) = string(baselineList(i).method);
    weight(i) = string(baselineList(i).weightLabel);
    order(i) = baselineList(i).order;
    CLperf(i) = baselineList(i).CLperf;
    stable(i) = baselineList(i).stable;
end
tbl = table(name, method, weight, order, CLperf, stable, ...
    'VariableNames', {'name', 'method', 'weight', 'controller_order', 'CLperf', 'controller_stable'});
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
