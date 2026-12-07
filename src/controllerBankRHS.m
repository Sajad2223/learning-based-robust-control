function [zdot, sig] = controllerBankRHS(t, z, ctx)
%CONTROLLERBANKRHS Closed-loop RHS for banked or fixed dynamic controllers.

x = z(1:2);
offset = 3;

y = x(1);
rho = y^2;
r = ctx.reference(t);
d = ctx.disturbance(t);
e = r - y;

if strcmp(ctx.mode, 'bank')
    nCtrl = numel(ctx.controllers);
    alpha = interpolationWeights(rho, ctx.rhoGrid);
else
    nCtrl = 1;
    alpha = 1;
end

ui = zeros(nCtrl, 1);
zkdot = [];
for i = 1:nCtrl
    cd = ctx.controllers(i).data;
    nx = cd.nx;
    if nx > 0
        xi = z(offset:offset+nx-1);
        offset = offset + nx;
        dxi = cd.A * xi + cd.B * e;
        ui(i) = cd.C * xi + cd.D * e;
        zkdot = [zkdot; dxi]; %#ok<AGROW>
    else
        ui(i) = cd.D * e;
    end
end

uRaw = alpha(:).' * ui(:);
u = max(min(uRaw, ctx.umax), -ctx.umax);

plantParams = ctx.params;
plantParams.applySaturation = false;
xdot = truePlantRHS(t, x, u, d, plantParams);
zdot = [xdot; zkdot];

if nargout > 1
    sig = struct('t', t, 'x', x, 'y', y, 'rho', rho, 'r', r, ...
        'e', e, 'uRaw', uRaw, 'u', u, 'd', d, 'alpha', alpha(:).', ...
        'localU', ui(:).');
end
end
