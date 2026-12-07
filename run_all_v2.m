function results = run_all_v2(runMode)
%RUN_ALL_V2 End-to-end v2 refinement pipeline.

if nargin < 1 || isempty(runMode)
    runMode = 'full';
end
rootDir = fileparts(mfilename('fullpath'));
addpath(fullfile(rootDir, 'src'));
cfg = makeConfigV2(runMode);

logFile = fullfile(cfg.logDir, ['run_all_v2_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.log']);
diary(logFile);
cleanupObj = onCleanup(@() diary('off')); %#ok<NASGU>

fprintf('\n=== V2 learned qLPV / LFT mu-synthesis demo (%s) ===\n', cfg.runMode);
fprintf('Log file: %s\n', logFile);

diag = diagnosePreviousResults(cfg);
env = check_environment();

oracleData = simulateOpenLoopDataV2(cfg.data.oracle, cfg);
oracleModel = learnQLPVModelV2(oracleData, cfg);

noisyData = simulateOpenLoopDataV2(cfg.data.noisy, cfg);
estOpts = struct('mode', noisyData.mode, 'figDir', cfg.figDir);
[noisyData.train, ~] = estimateDerivativesV2(noisyData.train, estOpts);
[noisyData.validation, ~] = estimateDerivativesV2(noisyData.validation, estOpts);
[noisyData.test, ~] = estimateDerivativesV2(noisyData.test, estOpts);
noisyModel = learnQLPVModelV2(noisyData, cfg);

if strcmpi(cfg.runMode, 'full')
    mismatchData = simulateOpenLoopDataV2(cfg.data.mismatch, cfg); %#ok<NASGU>
else
    mismatchData = [];
end

uncertainty = bootstrapUncertaintyV2(noisyModel, noisyData, cfg);
plants = buildLocalPlants(noisyModel, uncertainty, cfg.plants);
weights = buildWeightsV2(cfg);
tunedWeights = tuneWeightsV2(plants, weights, noisyModel, noisyData, cfg);
Kfull = designMuControllerBankV2(plants, tunedWeights, cfg);
Kred = reduceControllerBank(Kfull, plants, cfg);
baselines = designBaselinesV2(plants, tunedWeights, cfg);
simResults = simulateClosedLoopNonlinearV2(Kred, baselines, noisyModel, cfg, 'final_test');
mc = runMonteCarloValidation(Kred, Kfull, baselines, noisyModel, cfg);
frozen = frozenScheduledAnalysis(Kred, noisyModel, cfg, 'reduced');
robustness = analyzeRobustnessV2(plants, Kred, frozen, cfg);
figs = makePlotsV2(noisyData, noisyModel, uncertainty, tunedWeights, Kfull, Kred, simResults, mc, robustness, frozen, cfg);
summary = saveSummaryV2(env, noisyData, noisyModel, uncertainty, tunedWeights, Kfull, Kred, baselines, simResults, mc, robustness, cfg);

results = struct('cfg',cfg,'diag',diag,'env',env,'oracleModel',oracleModel, ...
    'noisyModel',noisyModel,'uncertainty',uncertainty,'plants',plants, ...
    'weights',tunedWeights,'Kfull',Kfull,'Kred',Kred,'baselines',baselines, ...
    'simResults',simResults,'mc',mc,'frozen',frozen,'robustness',robustness, ...
    'figs',figs,'summary',summary,'logFile',logFile);

fprintf('\n=== V2 demo complete ===\n');
fprintf('Paper table: %s\n', fullfile(cfg.tableDir, 'paper_main_table_v2.csv'));
fprintf('Monte Carlo summary: %s\n', fullfile(cfg.tableDir, 'monte_carlo_summary.csv'));
fprintf('Reduced bank: %s\n', fullfile(cfg.dataDir, 'Kbank_reduced.mat'));
fprintf('README: %s\n', fullfile(cfg.rootDir, 'README_v2.md'));
end
