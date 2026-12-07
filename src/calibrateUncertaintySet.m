function uncertainty = calibrateUncertaintySet(uncertainty, model, data, cfg)
%CALIBRATEUNCERTAINTYSET Expand parameter intervals to validation coverage.

opts = cfg.uncertainty;
nom = uncertainty.thetaNominal(:);
rawRadius = uncertainty.rawAbsRadius(:) * opts.expansionFactor;
floorRadius = opts.minRelativeUncertainty * max(abs(nom), 1e-3);
capRadius = opts.maxRelativeUncertainty * max(abs(nom), 1e-3);
baseRadius = min(max(rawRadius, floorRadius), capRadius);

PhiV = model.validation.Phi;
yV = model.validation.x2dotTarget;
PhiT = model.test.Phi;
yT = model.test.x2dotTarget;

scale = 1.0;
maxScale = opts.maxRelativeUncertainty / max(opts.minRelativeUncertainty, eps);
coverage = 0;
while scale <= maxScale + 1e-12
    rad = min(scale*baseRadius, capRadius);
    boundV = abs(PhiV) * rad + 2.0*std(model.train.residual);
    resV = abs(yV - PhiV*nom);
    coverage = mean(resV <= boundV);
    if coverage >= opts.targetCoverage
        break;
    end
    scale = scale * 1.25;
end

rad = min(scale*baseRadius, capRadius);
boundV = abs(PhiV) * rad + 2.0*std(model.train.residual);
boundT = abs(PhiT) * rad + 2.0*std(model.train.residual);
resV = abs(yV - PhiV*nom);
resT = abs(yT - PhiT*nom);

uncertainty.calibratedScale = scale;
uncertainty.absRadius = rad;
uncertainty.relRadius = rad ./ max(abs(nom), 1e-3);
uncertainty.ciLow = nom - rad;
uncertainty.ciHigh = nom + rad;
uncertainty.validationCoverage = mean(resV <= boundV);
uncertainty.testCoverage = mean(resT <= boundT);
uncertainty.targetCoverage = opts.targetCoverage;
uncertainty.residualStd = std(model.train.residual);
uncertainty.residualRms = sqrt(mean(model.train.residual.^2));
uncertainty.residualAlpha = max(3*uncertainty.residualStd, 0.02);
uncertainty.Wres = localResidualWeight(uncertainty.residualAlpha, opts.wb);

tbl = table(model.thetaNames, nom, uncertainty.rawCiLow, uncertainty.rawCiHigh, ...
    uncertainty.ciLow, uncertainty.ciHigh, uncertainty.absRadius, uncertainty.relRadius, ...
    repmat(uncertainty.validationCoverage,4,1), repmat(uncertainty.testCoverage,4,1), ...
    'VariableNames', {'parameter','nominal','raw_ci_low','raw_ci_high', ...
    'cal_ci_low','cal_ci_high','abs_radius','rel_radius','validation_coverage','test_coverage'});
writetable(tbl, fullfile(opts.tableDir, ['uncertainty_calibration_' model.mode '.csv']));
writetable(tbl, fullfile(opts.tableDir, 'uncertainty_calibration.csv'));

save(fullfile(opts.dataDir, 'uncertainty_calibration.mat'), 'uncertainty');
localPlotCoverage(model, uncertainty, boundV, resV, opts);

fprintf('Uncertainty coverage %s: validation %.3f, test %.3f, scale %.3g\n', ...
    model.mode, uncertainty.validationCoverage, uncertainty.testCoverage, scale);
end

function W = localResidualWeight(alpha, wb)
W = [];
if exist('tf', 'file') == 2
    try
        s = tf('s');
        W = alpha * (s/wb + 1) / (s/(10*wb) + 1);
    catch
        W = [];
    end
end
end

function localPlotCoverage(model, uncertainty, boundV, resV, opts)
f = figure('Visible','off','Color','w');
tiledlayout(f, 2, 1, 'TileSpacing','compact');
nexttile; hold on; grid on;
idx = 1:min(2500, numel(resV));
plot(idx, resV(idx), 'k');
plot(idx, boundV(idx), 'r--');
ylabel('|validation residual|'); legend({'residual','calibrated bound'}, 'Location','best');
title(sprintf('Uncertainty coverage %s: validation %.1f%%, test %.1f%%', ...
    model.mode, 100*uncertainty.validationCoverage, 100*uncertainty.testCoverage));
nexttile; hold on; grid on;
bar(categorical(model.thetaNames), uncertainty.relRadius);
ylabel('relative radius'); xlabel('parameter');
util_savefig(f, fullfile(opts.figDir, ['uncertainty_coverage_' model.mode]));
util_savefig(f, fullfile(opts.figDir, 'uncertainty_coverage'));
close(f);
end
