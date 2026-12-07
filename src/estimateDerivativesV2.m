function [trajs, diag] = estimateDerivativesV2(trajs, opts)
%ESTIMATEDERIVATIVESV2 Estimate derivatives with diagnostics for noisy data.

if nargin < 2 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
diag = repmat(struct('trajectory', [], 'method', '', 'x2dotRmse', NaN, ...
    'smoothingWindow', NaN), numel(trajs), 1);

for k = 1:numel(trajs)
    t = trajs(k).t(:);
    x = trajs(k).x_meas;
    [dx, method, win] = localEstimate(t, x, opts);
    trajs(k).xdot_est = dx;
    diag(k).trajectory = k;
    diag(k).method = method;
    diag(k).smoothingWindow = win;
    if isfield(trajs(k), 'xdot_true') && ~isempty(trajs(k).xdot_true)
        diag(k).x2dotRmse = sqrt(mean((dx(:,2) - trajs(k).xdot_true(:,2)).^2));
    end
end

if isfield(opts, 'figDir') && ~isempty(opts.figDir)
    localPlotDerivativeDiag(trajs, opts);
end
end

function [dx, method, win] = localEstimate(t, x, opts)
dt = median(diff(t));
n = numel(t);
win = max(7, 2*floor(opts.sgolayWindowSeconds / dt / 2) + 1);
win = min(win, 2*floor((n-1)/2)+1);
if win < 7, win = min(n - mod(n+1,2), n); end

if exist('sgolayfilt', 'file') == 2 && win > opts.sgolayOrder
    xs = sgolayfilt(x, opts.sgolayOrder, win);
    method = 'savitzky_golay';
elseif exist('csaps', 'file') == 2
    xs = zeros(size(x));
    for j = 1:size(x,2)
        pp = csaps(t, x(:,j), opts.splineP);
        xs(:,j) = fnval(pp, t);
    end
    method = 'smoothing_spline';
else
    alpha = exp(-2*pi*opts.lowpassHz*dt);
    xs = filter(1-alpha, [1, -alpha], x);
    method = 'finite_difference_lowpass';
end

dx = zeros(size(xs));
for j = 1:size(xs, 2)
    dx(:,j) = gradient(xs(:,j), t);
end
end

function localPlotDerivativeDiag(trajs, opts)
tr = trajs(1);
if isempty(tr.xdot_est) || isempty(tr.xdot_true)
    return;
end
f = figure('Visible','off','Color','w');
tiledlayout(f, 3, 1, 'TileSpacing','compact');
nexttile; plot(tr.t, tr.xdot_true(:,2), 'k', tr.t, tr.xdot_est(:,2), 'r--'); grid on;
ylabel('x2dot'); legend({'true','estimated'}, 'Location','best');
title('Derivative estimation diagnostic');
nexttile; plot(tr.t, tr.xdot_est(:,2) - tr.xdot_true(:,2)); grid on;
ylabel('estimate error');
nexttile; scatter(tr.xdot_true(:,2), tr.xdot_est(:,2), 6, 'filled', 'MarkerFaceAlpha', 0.3); grid on;
xlabel('true x2dot'); ylabel('estimated x2dot');
util_savefig(f, fullfile(opts.figDir, ['derivative_estimation_' opts.mode]));
close(f);
end

function opts = localDefaults(opts)
defaults = struct('mode', 'noisy', 'sgolayOrder', 3, ...
    'sgolayWindowSeconds', 0.25, 'splineP', 0.995, ...
    'lowpassHz', 2.0, 'figDir', '');
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end
