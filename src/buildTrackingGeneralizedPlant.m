function P = buildTrackingGeneralizedPlant(localPlant, weights, opts)
%BUILDTRACKINGGENERALIZEDPLANT Generalized plant for u_fb = K*(r_cmd-y-n).

if nargin < 3, opts = struct(); end
if ~isfield(opts, 'useUncertain'), opts.useUncertain = true; end

G = [];
if opts.useUncertain && isfield(localPlant, 'P_unc') && ~isempty(localPlant.P_unc)
    G = localPlant.P_unc;
elseif isfield(localPlant, 'G_nom') && ~isempty(localPlant.G_nom)
    G = localPlant.G_nom;
end

if isempty(G)
    error('buildTrackingGeneralizedPlant:noPlant', 'No plant available.');
end

try
    if size(G,2) == 1
        G.InputName = {'u'};
    else
        G.InputName = {'u','d'};
    end
    G.OutputName = {'y'};
    Wp = weights.Wp; Wp.InputName = {'e'}; Wp.OutputName = {'z_e'};
    Wu = weights.Wu; Wu.InputName = {'u'}; Wu.OutputName = {'z_u'};
    if size(G,2) == 1
        sumblk1 = sumblk('e = r - y - n');
        P = connect(G, Wp, Wu, sumblk1, {'r','n','u'}, {'z_e','z_u','e'});
    else
        sumblk1 = sumblk('e = r - y - n');
        P = connect(G, Wp, Wu, sumblk1, {'r','d','n','u'}, {'z_e','z_u','e'});
    end
    P.UserData = struct('construction', 'explicit_tracking_generalized_plant');
catch ME
    warning('buildTrackingGeneralizedPlant:connectFailed', ...
        'Explicit connect failed (%s); falling back to augw.', ME.message);
    if isfield(localPlant, 'G_unc') && ~isempty(localPlant.G_unc) && opts.useUncertain
        P = augw(localPlant.G_unc, weights.Wp, weights.Wu, []);
    else
        P = augw(localPlant.G_nom, weights.Wp, weights.Wu, []);
    end
    P.UserData = struct('construction', 'augw_fallback_tracking_error_convention');
end
end
