function uncertainty = bootstrapUncertaintyV2(model, data, cfg)
%BOOTSTRAPUNCERTAINTYV2 Row, trajectory, and residual bootstrap intervals.

if nargin < 3 || isempty(cfg)
    cfg = makeConfigV2('fast');
end
opts = cfg.uncertainty;
if ~exist(opts.dataDir, 'dir'), mkdir(opts.dataDir); end
if ~exist(opts.tableDir, 'dir'), mkdir(opts.tableDir); end
rng(opts.seed);

fprintf('\n--- Bootstrapping v2 uncertainty (%s) ---\n', model.mode);
if ~data.options.useTrueDerivatives && (isempty(data.train(1).xdot_est) || isempty(data.validation(1).xdot_est))
    estOpts = struct('mode', data.mode, 'figDir', cfg.figDir);
    [data.train, ~] = estimateDerivativesV2(data.train, estOpts);
    [data.validation, ~] = estimateDerivativesV2(data.validation, estOpts);
    [data.test, ~] = estimateDerivativesV2(data.test, estOpts);
end

Phi = model.train.Phi;
y = model.train.x2dotTarget;
n = size(Phi,1);
p = size(Phi,2);
B = opts.nBootstrap;
thetaRow = zeros(B,p);
thetaRes = zeros(B,p);
lambda = max(model.ridgeLambda, 1e-12*trace(Phi.'*Phi)/p);

for b = 1:B
    idx = randi(n,n,1);
    thetaRow(b,:) = ((Phi(idx,:).'*Phi(idx,:)) + lambda*eye(p)) \ (Phi(idx,:).'*y(idx));
    res = model.train.residual(randi(n,n,1));
    yb = Phi*model.theta(:) + res;
    thetaRes(b,:) = ((Phi.'*Phi) + lambda*eye(p)) \ (Phi.'*yb);
end

thetaTraj = localTrajectoryBootstrap(data.train, data.options.useTrueDerivatives, B, lambda);
thetaBoot = [thetaRow; thetaRes; thetaTraj];
ciLowRaw = localPercentile(thetaBoot, 2.5).';
ciHighRaw = localPercentile(thetaBoot, 97.5).';
nom = model.theta(:);
rawRadius = max(abs(nom-ciLowRaw), abs(ciHighRaw-nom));

uncertainty = struct();
uncertainty.mode = model.mode;
uncertainty.thetaNominal = nom;
uncertainty.thetaNames = model.thetaNames;
uncertainty.thetaBootstrap = thetaBoot;
uncertainty.rawAbsRadius = rawRadius;
uncertainty.rawCiLow = nom - rawRadius;
uncertainty.rawCiHigh = nom + rawRadius;
uncertainty.options = opts;

uncertainty = calibrateUncertaintySet(uncertainty, model, data, cfg);
save(fullfile(opts.dataDir, ['uncertainty_' model.mode '.mat']), 'uncertainty', 'model', '-v7.3');
end

function thetaTraj = localTrajectoryBootstrap(trajs, useTrue, B, lambda)
thetaTraj = zeros(B,4);
for b = 1:B
    Phi = []; y = [];
    idxTraj = randi(numel(trajs), numel(trajs), 1);
    for ii = 1:numel(idxTraj)
        tr = trajs(idxTraj(ii));
        if useTrue
            dx = tr.xdot_true; x = tr.x;
        else
            dx = tr.xdot_est; x = tr.x_meas;
        end
        idx = (3:numel(tr.t)-2).';
        x1 = x(idx,1); x2 = x(idx,2); rho = x1.^2; u = tr.u(idx);
        Phi = [Phi; [x1, rho.*x1, x2, u]]; %#ok<AGROW>
        y = [y; dx(idx,2)]; %#ok<AGROW>
    end
    thetaTraj(b,:) = ((Phi.'*Phi) + lambda*eye(4)) \ (Phi.'*y);
end
end

function q = localPercentile(X, pct)
X = sort(X,1);
n = size(X,1);
pos = 1 + (n-1)*pct/100;
lo = floor(pos); hi = ceil(pos);
if lo == hi
    q = X(lo,:);
else
    q = (1-(pos-lo))*X(lo,:) + (pos-lo)*X(hi,:);
end
end
