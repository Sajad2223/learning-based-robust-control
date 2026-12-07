% Fast smoke tests for the learned qLPV/mu prototype.

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(rootDir);
addpath(fullfile(rootDir, 'src'));

fprintf('\n=== Running smoke tests ===\n');

check_environment();

dataOpts = struct('seed', 11, 'nTrain', 2, 'nTest', 1, 'T', 3.0, 'dt', 0.03, ...
    'inputAmplitude', 2.0, 'measurementNoiseStd', 0, 'disturbanceStd', 0.01, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
data = simulateOpenLoopData(dataOpts);
assert(all(isfinite(data.train(1).x(:))), 'Training data contains nonfinite values.');
assert(all(isfinite(data.test(1).u(:))), 'Test input contains nonfinite values.');

learnOpts = struct('useTrueDerivatives', true, 'useRobustRegression', false, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
model = learnQLPVModel(data, learnOpts);
assert(all(isfinite(model.theta)), 'Learned theta contains nonfinite values.');

uncOpts = struct('seed', 12, 'nBootstrap', 25, 'minRelativeUncertainty', 0.05, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
uncertainty = bootstrapUncertainty(model, data, uncOpts);
assert(all(isfinite(uncertainty.absRadius)), 'Uncertainty radius contains nonfinite values.');

plantOpts = struct('nGrid', 3, 'rhoMaxCap', 1.6, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
plants = buildLocalPlants(model, uncertainty, plantOpts);
assert(numel(plants.local) == 3, 'Unexpected number of local plants.');

alpha = interpolationWeights([plants.rhoGrid(1); mean(plants.rhoGrid); plants.rhoGrid(end)], plants.rhoGrid);
assert(all(alpha(:) >= -1e-12), 'Interpolation weights are negative.');
assert(max(abs(sum(alpha, 2) - 1)) < 1e-10, 'Interpolation weights do not sum to one.');

weights = buildWeights(plants, struct('dataDir', fullfile(rootDir, 'results', 'data')));
synthOpts = struct('tryMusyn', false, 'tryHinf', false, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
Kbank = designMuControllerBank(plants, weights, synthOpts);
baseOpts = struct('tryMusyn', false, 'tryHinf', false, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
baselines = designBaselines(plants, weights, Kbank, baseOpts);

simOpts = struct('T', 2.0, 'dt', 0.02, 'umax', 8, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
simResults = simulateClosedLoopNonlinear(Kbank, baselines, plants, simOpts);
assert(all(isfinite(simResults.records(1).x(:))), 'Closed-loop state contains nonfinite values.');

robustness = analyzeRobustness(plants, Kbank, baselines, ...
    struct('enableRobustPerf', false, 'dataDir', fullfile(rootDir, 'results', 'data')));
figures = makePlots(data, model, uncertainty, plants, Kbank, baselines, simResults, robustness, ...
    struct('figDir', fullfile(rootDir, 'results', 'figures')));
assert(~isempty(figures), 'No figures were written.');
assert(exist(fullfile(rootDir, 'results', 'data', 'learned_model.mat'), 'file') == 2, ...
    'learned_model.mat was not written.');

fprintf('=== Smoke tests passed ===\n');
