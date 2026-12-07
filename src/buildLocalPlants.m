function plants = buildLocalPlants(model, uncertainty, opts)
%BUILDLOCALPLANTS Build nominal and uncertain local LFT/qLPV plants.

if nargin < 3 || isempty(opts)
    opts = struct();
end
opts = localDefaults(opts);
if ~exist(opts.dataDir, 'dir')
    mkdir(opts.dataDir);
end

fprintf('\n--- Building local plants ---\n');

rhoEnvelope = max([model.rhoTrainMax, 0.05]);
rhoMax = min(opts.rhoMaxCap, opts.rhoMaxExpansion * rhoEnvelope);
rhoMax = max(rhoMax, 0.25);
rhoGrid = linspace(0, rhoMax, opts.nGrid);

theta = model.theta(:);
rad = uncertainty.absRadius(:);
hasSS = exist('ss', 'file') == 2;
hasUreal = exist('ureal', 'file') == 2 && exist('uss', 'file') == 2;

local = repmat(struct('rho', [], 'A_nom', [], 'B_nom', [], 'Bd_nom', [], ...
    'C', [], 'D', [], 'G_nom', [], 'Gd_nom', [], 'G_unc', [], ...
    'P_unc', [], 'uncertainAvailable', false), 1, numel(rhoGrid));

for i = 1:numel(rhoGrid)
    rho = rhoGrid(i);
    A = [0, 1; theta(1) + theta(2)*rho, theta(3)];
    Bu = [0; theta(4)];
    Bd = [0; 1 / model.params.m];
    C = [1, 0];
    D = 0;

    local(i).rho = rho;
    local(i).A_nom = A;
    local(i).B_nom = Bu;
    local(i).Bd_nom = Bd;
    local(i).C = C;
    local(i).D = D;

    if hasSS
        local(i).G_nom = ss(A, Bu, C, D);
        local(i).Gd_nom = ss(A, Bd, C, D);
    end

    if hasSS && hasUreal
        try
            th1 = ureal('th1', theta(1), 'Range', sort([theta(1)-rad(1), theta(1)+rad(1)]));
            th2 = ureal('th2', theta(2), 'Range', sort([theta(2)-rad(2), theta(2)+rad(2)]));
            th3 = ureal('th3', theta(3), 'Range', sort([theta(3)-rad(3), theta(3)+rad(3)]));
            th4 = ureal('th4', theta(4), 'Range', sort([theta(4)-rad(4), theta(4)+rad(4)]));

            Aunc = [0, 1; th1 + th2*rho, th3];
            BuUnc = [0; th4];
            Bunc = [BuUnc, Bd];
            local(i).G_unc = ss(Aunc, BuUnc, C, D);
            local(i).P_unc = ss(Aunc, Bunc, C, [0, 0]);
            local(i).uncertainAvailable = true;
        catch ME
            warning('buildLocalPlants:uncertainFailed', ...
                'Could not build uncertain plant at rho=%.3g: %s', rho, ME.message);
        end
    end
end

plants = struct();
plants.local = local;
plants.rhoGrid = rhoGrid(:);
plants.rhoMax = rhoMax;
plants.thetaNominal = theta;
plants.thetaRadius = rad;
plants.uncertainty = uncertainty;
plants.params = model.params;
plants.hasSS = hasSS;
plants.hasUreal = hasUreal;
plants.notes = ['Each local plant fixes rho and represents learned coefficient ', ...
    'uncertainty through independent ureal blocks. The residual dynamic ', ...
    'weight is saved separately to keep the synthesis interconnection transparent.'];
plants.options = opts;

fprintf('rho grid: %s\n', mat2str(rhoGrid, 4));
fprintf('Uncertain plant objects available: %d\n', all([local.uncertainAvailable]));

save(fullfile(opts.dataDir, 'local_plants.mat'), 'plants');
end

function opts = localDefaults(opts)
defaults = struct('nGrid', 5, 'rhoMaxExpansion', 1.15, 'rhoMaxCap', 2.5, ...
    'dataDir', fullfile(pwd, 'results', 'data'));
fields = fieldnames(defaults);
for i = 1:numel(fields)
    if ~isfield(opts, fields{i}) || isempty(opts.(fields{i}))
        opts.(fields{i}) = defaults.(fields{i});
    end
end
end
