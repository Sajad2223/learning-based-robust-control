function alpha = interpolationWeights(rho, rhoGrid)
%INTERPOLATIONWEIGHTS Piecewise-linear nonnegative scheduling weights.

rhoGrid = rhoGrid(:).';
if isempty(rhoGrid)
    error('interpolationWeights:emptyGrid', 'rhoGrid must not be empty.');
end
if any(diff(rhoGrid) < 0)
    error('interpolationWeights:unsortedGrid', 'rhoGrid must be sorted ascending.');
end

rho = rho(:);
alpha = zeros(numel(rho), numel(rhoGrid));

for j = 1:numel(rho)
    r = min(max(rho(j), rhoGrid(1)), rhoGrid(end));
    if numel(rhoGrid) == 1 || r <= rhoGrid(1)
        alpha(j, 1) = 1;
    elseif r >= rhoGrid(end)
        alpha(j, end) = 1;
    else
        idx = find(rhoGrid <= r, 1, 'last');
        idx = min(idx, numel(rhoGrid)-1);
        span = rhoGrid(idx+1) - rhoGrid(idx);
        if span <= eps
            alpha(j, idx) = 1;
        else
            beta = (r - rhoGrid(idx)) / span;
            alpha(j, idx) = 1 - beta;
            alpha(j, idx+1) = beta;
        end
    end
end

alpha(abs(alpha) < 10*eps) = 0;
rowSums = sum(alpha, 2);
alpha = alpha ./ rowSums;
end
