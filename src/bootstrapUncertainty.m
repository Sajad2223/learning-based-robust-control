function uncertainty = bootstrapUncertainty(model, data, opts)
%BOOTSTRAPUNCERTAINTY Convert learning error into conservative uncertainty.

if nargin < 3 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end
rng(opts.seed);

fprintf('\n--- Bootstrapping parameter uncertainty ---\n');
Phi = model.train.Phi;
y = model.train.x2dotTrue;
n = size(Phi, 1);
p = size(Phi, 2);
B = opts.nBootstrap;
thetaBoot = zeros(B, p);

gramScale = trace(Phi.' * Phi) / p;
lambda = max(model.ridgeLambda, 1e-12 * gramScale);

for b = 1:B
    idx = randi(n, n, 1);
    Xb = Phi(idx, :);
    yb = y(idx);
    thetaBoot(b, :) = ((Xb.' * Xb) + lambda * eye(p)) \ (Xb.' * yb);
end

ciLowRaw = localPercentile(thetaBoot, 2.5).';
ciHighRaw = localPercentile(thetaBoot, 97.5).';
nom = model.theta(:);

halfWidth = max(abs(nom - ciLowRaw), abs(ciHighRaw - nom));
halfWidth = opts.expansionFactor * halfWidth;
minHalfWidth = opts.minRelativeUncertainty * max(abs(nom), 1e-3);
halfWidth = max(halfWidth, minHalfWidth);

ciLow = nom - halfWidth;
ciHigh = nom + halfWidth;
relRadius = halfWidth ./ max(abs(nom), 1e-3);

resStd = std(model.train.residual);
resRms = sqrt(mean(model.train.residual.^2));
alpha = max([3*resStd, 3*resRms, opts.minResidualWeight]);

Wres = [];
if exist('tf', 'file') == 2
    try
        s = tf('s');
        Wres = alpha * (s/opts.wb + 1) / (s/(10*opts.wb) + 1);
    catch ME
        warning('bootstrapUncertainty:weightBuildFailed', ...
            'Could not build residual weight (%s). Storing scalar bound only.', ME.message);
    end
end

uncertainty = struct();
uncertainty.thetaNames = model.thetaNames;
uncertainty.thetaNominal = nom;
uncertainty.thetaBootstrap = thetaBoot;
uncertainty.ciLowRaw = ciLowRaw;
uncertainty.ciHighRaw = ciHighRaw;
uncertainty.ciLow = ciLow;
uncertainty.ciHigh = ciHigh;
uncertainty.absRadius = halfWidth;
uncertainty.relRadius = relRadius;
uncertainty.expansionFactor = opts.expansionFactor;
uncertainty.minRelativeUncertainty = opts.minRelativeUncertainty;
uncertainty.residualStd = resStd;
uncertainty.residualRms = resRms;
uncertainty.residualAlpha = alpha;
uncertainty.Wres = Wres;
uncertainty.notes = ['Parameter intervals are bootstrap 95% intervals expanded about the ', ...
    'least-squares estimate and floored by a minimum relative uncertainty. ', ...
    'The residual weight is reported but not hidden inside synthesis unless explicitly used.'];
uncertainty.options = opts;

fprintf('Bootstrap samples: %d\n', B);
for i = 1:numel(nom)
    fprintf('%s: nominal=% .6f, CI=[% .6f, % .6f], rel radius=%.3f\n', ...
        model.thetaNames{i}, nom(i), ciLow(i), ciHigh(i), relRadius(i));
end
fprintf('Residual acceleration std=%.4g, scalar residual alpha=%.4g\n', resStd, alpha);

save(fullfile(opts.dataDir, 'learned_model.mat'), 'model', 'uncertainty');
writetable(localUncertaintyTable(model, uncertainty), ...
    fullfile(opts.dataDir, 'theta_uncertainty.csv'));
end

function q = localPercentile(X, pct)
X = sort(X, 1);
n = size(X, 1);
pos = 1 + (n - 1) * pct / 100;
lo = floor(pos);
hi = ceil(pos);
if lo == hi
    q = X(lo, :);
else
    w = pos - lo;
    q = (1 - w) * X(lo, :) + w * X(hi, :);
end
end

function tbl = localUncertaintyTable(model, uncertainty)
tbl = table(model.thetaNames, uncertainty.thetaNominal, uncertainty.ciLow, ...
    uncertainty.ciHigh, uncertainty.absRadius, uncertainty.relRadius, ...
    model.trueTheta, ...
    'VariableNames', {'parameter', 'nominal', 'ci_low', 'ci_high', ...
    'abs_radius', 'rel_radius', 'true_value'});
end

function opts = localDefaults(opts)
defaults = struct('seed', 2, 'nBootstrap', 250, 'expansionFactor', 1.25, ...
    'minRelativeUncertainty', 0.04, 'minResidualWeight', 0.02, ...
    'wb', 2.0, 'dataDir', fullfile(pwd, 'results', 'data'));
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end
