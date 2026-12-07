function ref = referenceCommandFilter(t, rRaw, opts)
%REFERENCECOMMANDFILTER Smooth raw reference and estimate derivatives.

if nargin < 3, opts = struct(); end
if ~isfield(opts, 'wn'), opts.wn = 2.5; end
if ~isfield(opts, 'zeta'), opts.zeta = 0.95; end
if ~isfield(opts, 'enabled'), opts.enabled = true; end

t = t(:);
rRaw = rRaw(:);
if ~opts.enabled
    r = rRaw;
else
    wn = opts.wn; z = opts.zeta;
    A = [0 1; -wn^2 -2*z*wn];
    B = [0; wn^2];
    C = [1 0; 0 1; -wn^2 -2*z*wn];
    D = [0; 0; wn^2];
    sys = ss(A,B,C,D);
    try
        y = lsim(sys, rRaw, t, [rRaw(1); 0]);
    catch
        y = [rRaw, gradient(rRaw,t), gradient(gradient(rRaw,t),t)];
    end
    r = y(:,1);
end
rdot = gradient(r, t);
rddot = gradient(rdot, t);
ref = struct('t', t, 'raw', rRaw, 'cmd', r, 'cmdDot', rdot, 'cmdDDot', rddot);
end
