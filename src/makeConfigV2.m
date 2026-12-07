function cfg = makeConfigV2(runMode)
%MAKECONFIGV2 Central configuration for the v2 reproducible pipeline.

if nargin < 1 || isempty(runMode)
    runMode = 'full';
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
cfg = struct();
cfg.rootDir = rootDir;
cfg.runMode = char(runMode);
cfg.resultsDir = fullfile(rootDir, 'results_v2');
cfg.dataDir = fullfile(cfg.resultsDir, 'data');
cfg.tableDir = fullfile(cfg.resultsDir, 'tables');
cfg.figDir = fullfile(cfg.resultsDir, 'figures');
cfg.logDir = fullfile(cfg.resultsDir, 'logs');
cfg.diagDir = fullfile(cfg.resultsDir, 'diagnostics');

cfg.params = struct('m', 1.0, 'k0', 1.0, 'k3', 3.0, ...
    'c', 0.25, 'b', 1.0, 'umax', 8, 'applySaturation', false);

cfg.data = struct();
cfg.data.oracle = localDataMode('oracle');
cfg.data.noisy = localDataMode('noisy');
cfg.data.mismatch = localDataMode('mismatch');

cfg.learning = struct('useRobustRegression', true, ...
    'ridgeThreshold', 1e8, 'ridgeScale', 1e-8, ...
    'dataDir', cfg.dataDir, 'tableDir', cfg.tableDir, 'figDir', cfg.figDir);

cfg.uncertainty = struct('seed', 122, 'targetCoverage', 0.95, ...
    'expansionFactor', 1.25, 'minRelativeUncertainty', 0.015, ...
    'maxRelativeUncertainty', 0.35, 'wb', 2.0, ...
    'dataDir', cfg.dataDir, 'tableDir', cfg.tableDir, 'figDir', cfg.figDir);

cfg.weights = struct('dataDir', cfg.dataDir, 'tableDir', cfg.tableDir, ...
    'figDir', cfg.figDir);

cfg.synthesis = struct('tryMusyn', true, 'tryHinf', true, ...
    'dataDir', cfg.dataDir, 'tableDir', cfg.tableDir, ...
    'figDir', cfg.figDir, 'logDir', cfg.logDir);

cfg.tracking = struct('usePrefilter', true, 'useFeedforward', true, ...
    'prefilterWn', 2.6, 'prefilterZeta', 0.95, ...
    'fair2DOF', true, 'umax', cfg.params.umax);

cfg.reduction = struct('ordersToTry', [4 6 8 10 12 16 20], ...
    'normTolerance', 0.10, 'trackingTolerance', 0.10, ...
    'controlTolerance', 0.25, 'dataDir', cfg.dataDir, ...
    'tableDir', cfg.tableDir, 'figDir', cfg.figDir);

cfg.sim = struct('dt', 0.015, 'umax', cfg.params.umax, ...
    'dataDir', cfg.dataDir, 'tableDir', cfg.tableDir);

cfg.mc = struct('seed', 77, 'N', 50, 'T', 8.0, 'dt', 0.02, ...
    'dataDir', cfg.dataDir, 'tableDir', cfg.tableDir, 'figDir', cfg.figDir);

cfg.robust = struct('enableRobustPerf', true, 'sampleCount', 40, ...
    'dataDir', cfg.dataDir, 'tableDir', cfg.tableDir, 'figDir', cfg.figDir);

cfg.frozen = struct('nDense', 75, 'dataDir', cfg.dataDir, ...
    'tableDir', cfg.tableDir, 'figDir', cfg.figDir);

switch lower(cfg.runMode)
    case 'fast'
        cfg.data.oracle.nTrain = 4;
        cfg.data.oracle.nValidation = 2;
        cfg.data.oracle.nTest = 2;
        cfg.data.oracle.T = 6;
        cfg.data.oracle.dt = 0.03;
        cfg.data.noisy.nTrain = 5;
        cfg.data.noisy.nValidation = 2;
        cfg.data.noisy.nTest = 2;
        cfg.data.noisy.T = 6;
        cfg.data.noisy.dt = 0.03;
        cfg.data.mismatch.nTrain = 4;
        cfg.data.mismatch.nValidation = 2;
        cfg.data.mismatch.nTest = 2;
        cfg.data.mismatch.T = 5;
        cfg.data.mismatch.dt = 0.03;
        cfg.uncertainty.nBootstrap = 60;
        cfg.synthesis.maxIter = 3;
        cfg.synthesis.nGrid = 3;
        cfg.synthesis.weightTopN = 2;
        cfg.weights.maxCandidates = 5;
        cfg.mc.N = 5;
        cfg.mc.T = 4.0;
        cfg.frozen.nDense = 25;
        cfg.robust.sampleCount = 10;
    otherwise
        cfg.data.oracle.nTrain = 12;
        cfg.data.oracle.nValidation = 4;
        cfg.data.oracle.nTest = 4;
        cfg.data.noisy.nTrain = 12;
        cfg.data.noisy.nValidation = 4;
        cfg.data.noisy.nTest = 4;
        cfg.data.mismatch.nTrain = 8;
        cfg.data.mismatch.nValidation = 3;
        cfg.data.mismatch.nTest = 3;
        cfg.uncertainty.nBootstrap = 300;
        cfg.synthesis.maxIter = 6;
        cfg.synthesis.nGrid = 7;
        cfg.synthesis.weightTopN = 3;
        cfg.weights.maxCandidates = 12;
        cfg.mc.N = 50;
end

cfg.plants = struct('nGrid', cfg.synthesis.nGrid, 'rhoMaxExpansion', 1.15, ...
    'rhoMaxCap', 2.5, 'dataDir', cfg.dataDir);

dirs = {cfg.resultsDir, cfg.dataDir, cfg.tableDir, cfg.figDir, cfg.logDir, cfg.diagDir};
for i = 1:numel(dirs)
    if ~exist(dirs{i}, 'dir')
        mkdir(dirs{i});
    end
end
end

function d = localDataMode(modeName)
d = struct();
d.mode = modeName;
d.seed = 100;
d.nTrain = 12;
d.nValidation = 4;
d.nTest = 4;
d.T = 14;
d.dt = 0.02;
d.maxStep = 0.035;
d.inputAmplitude = 3.2;
d.measurementNoiseStd = 0.0;
d.velocityNoiseStd = 0.0;
d.disturbanceStd = 0.02;
d.useTrueDerivatives = strcmp(modeName, 'oracle');
d.includeActuatorLag = false;
d.actuatorTau = 0.08;
d.frictionCoeff = 0.0;
d.params = struct('m', 1.0, 'k0', 1.0, 'k3', 3.0, ...
    'c', 0.25, 'b', 1.0, 'umax', 8, 'applySaturation', false);
switch modeName
    case 'oracle'
        d.seed = 201;
        d.measurementNoiseStd = 0.0;
        d.velocityNoiseStd = 0.0;
        d.disturbanceStd = 0.01;
    case 'noisy'
        d.seed = 301;
        d.measurementNoiseStd = 0.01;
        d.velocityNoiseStd = 0.015;
        d.disturbanceStd = 0.04;
        d.useTrueDerivatives = false;
    case 'mismatch'
        d.seed = 401;
        d.measurementNoiseStd = 0.012;
        d.velocityNoiseStd = 0.018;
        d.disturbanceStd = 0.05;
        d.useTrueDerivatives = false;
        d.includeActuatorLag = true;
        d.actuatorTau = 0.09;
        d.frictionCoeff = 0.035;
end
end
