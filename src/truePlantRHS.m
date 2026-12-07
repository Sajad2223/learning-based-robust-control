function xdot = truePlantRHS(~, x, u, d, params)
%TRUEPLANTRHS Forced nonlinear mass-spring-damper with cubic stiffness.
%
% x1_dot = x2
% x2_dot = -(k0/m)x1 - (k3/m)x1^3 - (c/m)x2 + (b/m)u + d/m

if nargin < 5 || isempty(params)
    params = struct();
end
params = localDefaultParams(params);

if isa(u, 'function_handle')
    u = u();
end
if isa(d, 'function_handle')
    d = d();
end

u = double(u);
d = double(d);

if isfield(params, 'applySaturation') && params.applySaturation
    u = max(min(u, params.umax), -params.umax);
end

x1 = x(1);
x2 = x(2);

xdot = [ ...
    x2; ...
    -(params.k0/params.m)*x1 - (params.k3/params.m)*x1^3 ...
    - (params.c/params.m)*x2 + (params.b/params.m)*u + d/params.m];
end

function params = localDefaultParams(params)
defaults = struct('m', 1.0, 'k0', 1.0, 'k3', 3.0, 'c', 0.25, ...
    'b', 1.0, 'umax', 8, 'applySaturation', false);
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(params, fields{i}) || isempty(params.(fields{i}))
        params.(fields{i}) = defaults.(fields{i});
    end
end
end
