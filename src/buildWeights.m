function weights = buildWeights(plants, opts)
%BUILDWEIGHTS Build mixed-sensitivity weighting candidates.

if nargin < 2 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Building synthesis weights ---\n');

if exist('tf', 'file') ~= 2
    weights = struct('candidates', [], 'selectedIndex', NaN, ...
        'notes', 'Control System Toolbox tf is unavailable; controller design will use state-space PI fallbacks.', ...
        'options', opts);
    save(fullfile(opts.dataDir, 'weights.mat'), 'weights');
    return;
end

candSpec = [ ...
    struct('label', 'aggressive',   'lowGain', 25, 'wc', 2.2, 'highGain', 0.18, 'wu', 0.035); ...
    struct('label', 'nominal',      'lowGain', 18, 'wc', 1.5, 'highGain', 0.25, 'wu', 0.060); ...
    struct('label', 'conservative', 'lowGain', 10, 'wc', 0.9, 'highGain', 0.45, 'wu', 0.110); ...
    struct('label', 'very_conservative', 'lowGain', 6, 'wc', 0.55, 'highGain', 0.70, 'wu', 0.180)];

candidates = repmat(struct('label', '', 'Wp', [], 'Wu', [], 'description', ''), 1, numel(candSpec));
for i = 1:numel(candSpec)
    candidates(i).label = candSpec(i).label;
    candidates(i).Wp = localMakeWp(candSpec(i).lowGain, candSpec(i).wc, candSpec(i).highGain);
    candidates(i).Wu = tf(candSpec(i).wu);
    candidates(i).description = sprintf('Wp low/high %.3g/%.3g around %.3g rad/s, Wu %.3g', ...
        candSpec(i).lowGain, candSpec(i).highGain, candSpec(i).wc, candSpec(i).wu);
end

weights = struct();
weights.candidates = candidates;
weights.selectedIndex = NaN;
weights.rhoGrid = plants.rhoGrid;
weights.options = opts;

fprintf('Built %d weighting candidates.\n', numel(candidates));
save(fullfile(opts.dataDir, 'weights.mat'), 'weights');
end

function Wp = localMakeWp(lowGain, wc, highGain)
if exist('makeweight', 'file') == 2
    try
        Wp = makeweight(lowGain, wc, highGain);
        return;
    catch
        % Fall through to explicit rational expression.
    end
end
s = tf('s');
% First-order sensitivity weight with Wp(0)=lowGain and Wp(inf)=highGain.
Wp = (s / (wc / highGain) + lowGain) / (s / wc + 1);
end

function opts = localDefaults(opts)
defaults = struct('dataDir', fullfile(pwd, 'results', 'data'));
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end
