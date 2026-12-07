function dxdt = estimateDerivatives(t, x, method, opts)
%ESTIMATEDERIVATIVES Estimate state derivatives from sampled trajectories.

if nargin < 3 || isempty(method)
    method = 'finite_difference';
end
if nargin < 4 || isempty(opts)
    opts = struct();
end
if ~isfield(opts, 'sgolayOrder')
    opts.sgolayOrder = 3;
end
if ~isfield(opts, 'sgolayFrame')
    opts.sgolayFrame = 21;
end

t = t(:);
if size(x, 1) ~= numel(t)
    error('estimateDerivatives:dimensionMismatch', 'x must have one row per time sample.');
end

xUse = x;
switch lower(method)
    case {'sgolay', 'savitzky_golay', 'savitzky-golay'}
        if exist('sgolayfilt', 'file') == 2
            frame = min(opts.sgolayFrame, 2*floor((numel(t)-1)/2)+1);
            frame = max(frame, opts.sgolayOrder + 2 + mod(opts.sgolayOrder + 2, 2));
            if mod(frame, 2) == 0
                frame = frame + 1;
            end
            xUse = sgolayfilt(x, opts.sgolayOrder, frame);
        else
            warning('estimateDerivatives:missingSgolay', ...
                'sgolayfilt is unavailable; falling back to finite differences.');
        end
    case {'finite_difference', 'finite-difference', 'fd'}
        % No prefiltering.
    otherwise
        error('estimateDerivatives:unknownMethod', 'Unknown derivative method: %s', method);
end

dxdt = zeros(size(xUse));
for j = 1:size(xUse, 2)
    dxdt(:, j) = gradient(xUse(:, j), t);
end
end
