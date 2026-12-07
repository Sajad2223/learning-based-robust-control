function summary = saveSummary(env, model, uncertainty, plants, Kbank, baselines, simResults, robustness, figures, opts)
%SAVESUMMARY Persist compact result tables and a text summary.

if nargin < 10 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);

fprintf('\n--- Saving summary ---\n');

summaryTable = simResults.metrics;
summaryCsv = fullfile(opts.rootDir, 'results', 'summary_table.csv');
writetable(summaryTable, summaryCsv);

controllerMethods = [string({Kbank.controllers.method}).'; string(baselines.summary.method)];
fallbackUsed = any(contains(controllerMethods, 'fallback'));

summary = struct();
summary.summaryCsv = summaryCsv;
summary.learnedModelFile = fullfile(opts.rootDir, 'results', 'data', 'learned_model.mat');
summary.KbankFile = fullfile(opts.rootDir, 'results', 'data', 'Kbank.mat');
summary.figureCount = numel(figures);
summary.theta = model.theta;
summary.trueTheta = model.trueTheta;
summary.trainRmse = model.train.rmse;
summary.testRmse = model.test.rmse;
summary.rhoGrid = plants.rhoGrid;
summary.controllerMethods = controllerMethods;
summary.fallbackUsed = fallbackUsed;
summary.robustnessStatus = robustness.table.status;
summary.detected = struct('controlSystem', env.hasControlSystem, ...
    'robustControl', env.hasRobustControl, 'muSynthesis', env.hasMuSynthesis, ...
    'hinfSynthesis', env.hasHinfSynthesis, 'pid', env.hasPID);

try
    jsonTxt = jsonencode(summary, PrettyPrint=true);
catch
    jsonTxt = jsonencode(summary);
end
fid = fopen(fullfile(opts.rootDir, 'results', 'summary.json'), 'w');
if fid > 0
    fprintf(fid, '%s\n', jsonTxt);
    fclose(fid);
end

txtFile = fullfile(opts.rootDir, 'results', 'summary_report.txt');
fid = fopen(txtFile, 'w');
if fid > 0
    fprintf(fid, 'Learning-based LPV/LFT mu-synthesis prototype summary\n');
    fprintf(fid, 'Generated: %s\n\n', char(datetime('now')));
    fprintf(fid, 'Theta estimate: %s\n', mat2str(model.theta(:).', 6));
    fprintf(fid, 'True theta:     %s\n', mat2str(model.trueTheta(:).', 6));
    fprintf(fid, 'Train/Test RMSE: %.6g / %.6g\n', model.train.rmse, model.test.rmse);
    fprintf(fid, 'rho grid: %s\n', mat2str(plants.rhoGrid(:).', 4));
    fprintf(fid, 'Controller methods: %s\n', strjoin(controllerMethods, ', '));
    fprintf(fid, 'Fallback used: %d\n', fallbackUsed);
    fprintf(fid, 'Figures saved: %d\n', numel(figures));
    fprintf(fid, '\nClosed-loop metrics are in %s\n', summaryCsv);
    fclose(fid);
end

fprintf('Summary CSV saved to %s\n', summaryCsv);
fprintf('Summary report saved to %s\n', txtFile);
end

function opts = localDefaults(opts)
defaults = struct('rootDir', pwd);
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end
