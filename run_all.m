function results = run_all()
%RUN_ALL Reproduce the learned uncertain qLPV mu-control demo end to end.

rootDir = fileparts(mfilename('fullpath'));
if isempty(rootDir)
    rootDir = pwd;
end
addpath(fullfile(rootDir, 'src'));

if ~exist(fullfile(rootDir, 'results', 'logs'), 'dir')
    mkdir(fullfile(rootDir, 'results', 'logs'));
end
logFile = fullfile(rootDir, 'results', 'logs', ...
    ['run_all_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) '.log']);

diary(logFile);
cleanupObj = onCleanup(@() diary('off'));

fprintf('\n=== Learned qLPV / LFT mu-synthesis demo ===\n');
fprintf('Log file: %s\n', logFile);

env = check_environment();

cfg = struct();
cfg.rootDir = rootDir;
cfg.data = struct('seed', 1, 'nTrain', 8, 'nTest', 4, 'T', 18, 'dt', 0.015, ...
    'inputAmplitude', 3.2, 'measurementNoiseStd', 0.002, ...
    'disturbanceStd', 0.03, 'useTrueDerivatives', true, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.learn = struct('useTrueDerivatives', true, 'useRobustRegression', true, ...
    'ridgeThreshold', 1e8, 'ridgeScale', 1e-8, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.uncertainty = struct('seed', 2, 'nBootstrap', 250, 'expansionFactor', 1.25, ...
    'minRelativeUncertainty', 0.04, 'wb', 2.0, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.plants = struct('nGrid', 5, 'rhoMaxExpansion', 1.15, 'rhoMaxCap', 2.5, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.weights = struct('dataDir', fullfile(rootDir, 'results', 'data'));
cfg.synthesis = struct('tryMusyn', true, 'tryHinf', true, 'maxIter', 6, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.baselines = struct('tryMusyn', true, 'tryHinf', true, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.sim = struct('T', 14, 'dt', 0.01, 'umax', 8, ...
    'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.robust = struct('enableRobustPerf', true, 'dataDir', fullfile(rootDir, 'results', 'data'));
cfg.plot = struct('figDir', fullfile(rootDir, 'results', 'figures'));
cfg.summary = struct('rootDir', rootDir);

data = simulateOpenLoopData(cfg.data);
model = learnQLPVModel(data, cfg.learn);
uncertainty = bootstrapUncertainty(model, data, cfg.uncertainty);
plants = buildLocalPlants(model, uncertainty, cfg.plants);
weights = buildWeights(plants, cfg.weights);
Kbank = designMuControllerBank(plants, weights, cfg.synthesis);
baselines = designBaselines(plants, weights, Kbank, cfg.baselines);
simResults = simulateClosedLoopNonlinear(Kbank, baselines, plants, cfg.sim);
robustness = analyzeRobustness(plants, Kbank, baselines, cfg.robust);
figures = makePlots(data, model, uncertainty, plants, Kbank, baselines, simResults, robustness, cfg.plot);
summary = saveSummary(env, model, uncertainty, plants, Kbank, baselines, simResults, robustness, figures, cfg.summary);

results = struct('env', env, 'data', data, 'model', model, ...
    'uncertainty', uncertainty, 'plants', plants, 'weights', weights, ...
    'Kbank', Kbank, 'baselines', baselines, 'simResults', simResults, ...
    'robustness', robustness, 'figures', figures, 'summary', summary, ...
    'logFile', logFile);

fprintf('\n=== Demo complete ===\n');
fprintf('Summary CSV: %s\n', fullfile(rootDir, 'results', 'summary_table.csv'));
fprintf('Learned model: %s\n', fullfile(rootDir, 'results', 'data', 'learned_model.mat'));
fprintf('Controller bank: %s\n', fullfile(rootDir, 'results', 'data', 'Kbank.mat'));
fprintf('Figures: %s\n', fullfile(rootDir, 'results', 'figures'));
end
