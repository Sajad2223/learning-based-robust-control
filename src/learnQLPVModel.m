function model = learnQLPVModel(data, opts)
%LEARNQLPVMODEL Regress x2_dot on [x1, rho*x1, x2, u].

if nargin < 2 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Learning qLPV model ---\n');

[PhiTrain, yTrain, auxTrain] = localCollectRows(data.train, opts);
[PhiTest, yTest, auxTest] = localCollectRows(data.test, opts);

gram = PhiTrain.' * PhiTrain;
condGram = cond(gram);
lambda = 0;
method = 'ordinary least squares';

theta = [];
if opts.useRobustRegression && exist('robustfit', 'file') == 2
    try
        theta = robustfit(PhiTrain, yTrain, [], [], 'off');
        method = 'robustfit bisquare';
    catch ME
        warning('learnQLPVModel:robustfitFailed', ...
            'robustfit failed (%s); falling back to regularized least squares.', ME.message);
    end
end

if isempty(theta)
    if condGram > opts.ridgeThreshold
        lambda = opts.ridgeScale * trace(gram) / size(gram, 1);
        method = sprintf('ridge least squares, lambda=%g', lambda);
    end
    theta = (gram + lambda * eye(size(gram))) \ (PhiTrain.' * yTrain);
end

predTrain = PhiTrain * theta;
predTest = PhiTest * theta;
resTrain = yTrain - predTrain;
resTest = yTest - predTest;

params = data.params;
trueTheta = [-params.k0/params.m; -params.k3/params.m; -params.c/params.m; params.b/params.m];
thetaNames = {'theta1_x1'; 'theta2_rho_x1'; 'theta3_x2'; 'theta4_u'};

x1dotErrTrain = auxTrain.x1dot - auxTrain.x2;
x1dotErrTest = auxTest.x1dot - auxTest.x2;

model = struct();
model.theta = theta(:);
model.trueTheta = trueTheta(:);
model.thetaNames = thetaNames;
model.paramError = theta(:) - trueTheta(:);
model.fitMethod = method;
model.conditionNumber = condGram;
model.ridgeLambda = lambda;
model.train = struct('Phi', PhiTrain, 'x2dotTrue', yTrain, ...
    'x2dotPred', predTrain, 'residual', resTrain, ...
    'rmse', sqrt(mean(resTrain.^2)), ...
    'x1dotRmse', sqrt(mean(x1dotErrTrain.^2)), ...
    'aux', auxTrain);
model.test = struct('Phi', PhiTest, 'x2dotTrue', yTest, ...
    'x2dotPred', predTest, 'residual', resTest, ...
    'rmse', sqrt(mean(resTest.^2)), ...
    'x1dotRmse', sqrt(mean(x1dotErrTest.^2)), ...
    'aux', auxTest);
model.residualStats = struct( ...
    'trainMean', mean(resTrain), 'trainStd', std(resTrain), ...
    'trainMaxAbs', max(abs(resTrain)), ...
    'testMean', mean(resTest), 'testStd', std(resTest), ...
    'testMaxAbs', max(abs(resTest)));
model.rhoTrainMax = max(auxTrain.rho);
model.rhoTestMax = max(auxTest.rho);
model.trainingEnvelope = struct('x1MaxAbs', max(abs(auxTrain.x1)), ...
    'x2MaxAbs', max(abs(auxTrain.x2)), 'uMaxAbs', max(abs(auxTrain.u)), ...
    'rhoMax', max(auxTrain.rho));
model.params = params;
model.options = opts;

fprintf('Fit method: %s\n', method);
fprintf('Regression Gram condition number: %.3e\n', condGram);
fprintf('Theta estimate: [% .6f % .6f % .6f % .6f]\n', theta);
fprintf('True theta:     [% .6f % .6f % .6f % .6f]\n', trueTheta);
fprintf('Train/Test acceleration RMSE: %.4g / %.4g\n', model.train.rmse, model.test.rmse);
fprintf('x1_dot ~= x2 RMSE train/test: %.4g / %.4g\n', ...
    model.train.x1dotRmse, model.test.x1dotRmse);

save(fullfile(opts.dataDir, 'learned_model.mat'), 'model');
writetable(localThetaTable(model), fullfile(opts.dataDir, 'theta_estimates.csv'));
end

function [Phi, y, aux] = localCollectRows(trajs, opts)
Phi = [];
y = [];
aux = struct('x1', [], 'x2', [], 'u', [], 'rho', [], 'x1dot', []);

for k = 1:numel(trajs)
    tr = trajs(k);
    if opts.useTrueDerivatives && isfield(tr, 'xdot_true') && ~isempty(tr.xdot_true)
        dx = tr.xdot_true;
        idx = (1:numel(tr.t)).';
    else
        dx = estimateDerivatives(tr.t, tr.x, opts.derivativeMethod, opts);
        idx = (2:numel(tr.t)-1).';
    end

    x1 = tr.x(idx, 1);
    x2 = tr.x(idx, 2);
    rho = tr.rho(idx);
    u = tr.u(idx);
    Phi = [Phi; [x1, rho .* x1, x2, u]]; %#ok<AGROW>
    y = [y; dx(idx, 2)]; %#ok<AGROW>

    aux.x1 = [aux.x1; x1]; %#ok<AGROW>
    aux.x2 = [aux.x2; x2]; %#ok<AGROW>
    aux.u = [aux.u; u]; %#ok<AGROW>
    aux.rho = [aux.rho; rho]; %#ok<AGROW>
    aux.x1dot = [aux.x1dot; dx(idx, 1)]; %#ok<AGROW>
end
end

function opts = localDefaults(opts)
defaults = struct('useTrueDerivatives', true, 'useRobustRegression', true, ...
    'derivativeMethod', 'sgolay', 'ridgeThreshold', 1e8, ...
    'ridgeScale', 1e-8, 'dataDir', fullfile(pwd, 'results', 'data'));
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end

function tbl = localThetaTable(model)
tbl = table(model.thetaNames, model.theta, model.trueTheta, model.paramError, ...
    'VariableNames', {'parameter', 'estimate', 'true_value', 'error'});
end
