% Fast v2 smoke test.

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(rootDir);
addpath(fullfile(rootDir, 'src'));

fprintf('\n=== Running v2 smoke tests ===\n');
cfg = makeConfigV2('fast');
cfg.synthesis.tryMusyn = false;
cfg.synthesis.maxIter = 1;
cfg.weights.maxCandidates = 3;
cfg.mc.N = 2;

diagnosePreviousResults(cfg);
data = simulateOpenLoopDataV2(cfg.data.noisy, cfg);
[data.train, ~] = estimateDerivativesV2(data.train, struct('mode',data.mode,'figDir',cfg.figDir));
[data.validation, ~] = estimateDerivativesV2(data.validation, struct('mode',data.mode,'figDir',cfg.figDir));
[data.test, ~] = estimateDerivativesV2(data.test, struct('mode',data.mode,'figDir',cfg.figDir));

assert(~isequal(data.train(1).u, data.test(1).u), 'train/test inputs are not independent.');
model = learnQLPVModelV2(data, cfg);
assert(all(isfinite(model.theta)), 'theta is nonfinite.');

unc = bootstrapUncertaintyV2(model, data, cfg);
assert(all(isfinite(unc.absRadius)) && all(unc.absRadius > 0), 'bad uncertainty intervals.');

plants = buildLocalPlants(model, unc, cfg.plants);
weights = buildWeightsV2(cfg);
tuned = tuneWeightsV2(plants, weights, model, data, cfg);

P = buildTrackingGeneralizedPlant(plants.local(1), tuned.selected, struct('useUncertain', false));
assert(~isempty(P), 'tracking generalized plant did not build.');

Kfull = designMuControllerBankV2(plants, tuned, cfg);
assert(~isempty(Kfull.controllers(1).K), 'no local controller or fallback was produced.');
Kred = reduceControllerBank(Kfull, plants, cfg);
assert(~isempty(Kred.controllers(1).K), 'controller reduction crashed.');

baselines = designBaselinesV2(plants, tuned, cfg);
sim = simulateClosedLoopNonlinearV2(Kred, baselines, model, cfg, 'validation');
assert(all(isfinite(sim.records(1).x(:))), 'closed-loop simulation has NaN/Inf.');

a = interpolationWeights([plants.rhoGrid(1); mean(plants.rhoGrid); plants.rhoGrid(end)], plants.rhoGrid);
assert(all(a(:) >= -1e-12) && max(abs(sum(a,2)-1)) < 1e-10, 'bad interpolation weights.');

mc = runMonteCarloValidation(Kred, [], baselines, model, cfg);
frozen = frozenScheduledAnalysis(Kred, model, cfg, 'smoke');
rob = analyzeRobustnessV2(plants, Kred, frozen, cfg);
makePlotsV2(data, model, unc, tuned, Kfull, Kred, sim, mc, rob, frozen, cfg);
saveSummaryV2(check_environment(), data, model, unc, tuned, Kfull, Kred, baselines, sim, mc, rob, cfg);

assert(exist(fullfile(cfg.tableDir,'paper_main_table_v2.csv'),'file') == 2, 'paper table missing.');
assert(exist(fullfile(cfg.figDir,'monte_carlo_rms_boxplot.png'),'file') == 2, 'MC figure missing.');

fprintf('=== v2 smoke tests passed ===\n');
