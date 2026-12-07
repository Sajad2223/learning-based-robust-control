function weights = buildWeightsV2(cfg)
%BUILDWEIGHTSV2 Candidate mixed-sensitivity weights for validation tuning.

if nargin < 1 || isempty(cfg)
    cfg = makeConfigV2('fast');
end
opts = cfg.weights;
if ~exist(opts.dataDir, 'dir'), mkdir(opts.dataDir); end

fprintf('\n--- Building v2 weight candidates ---\n');

profiles = [ ...
    struct('label','smooth','lowGain',10,'wc',0.8,'highGain',0.7,'wu',0.20); ...
    struct('label','balanced','lowGain',20,'wc',1.5,'highGain',0.35,'wu',0.10); ...
    struct('label','tracking','lowGain',40,'wc',2.5,'highGain',0.20,'wu',0.06); ...
    struct('label','aggressive_tracking','lowGain',60,'wc',3.5,'highGain',0.15,'wu',0.04); ...
    struct('label','robust_low_order','lowGain',15,'wc',1.0,'highGain',0.45,'wu',0.18)];

gridLow = [10 20 40 60];
gridWc = [0.8 1.5 2.5 4.0];
gridHigh = [0.1 0.2 0.4 0.7];
gridWu = [0.03 0.05 0.1 0.2 0.4];

specs = profiles(:);
count = numel(specs);
for i = 1:numel(gridLow)
    for j = 1:numel(gridWc)
        for k = 1:numel(gridWu)
            if count >= cfg.weights.maxCandidates
                break;
            end
            count = count + 1;
            specs(count) = struct('label', sprintf('grid_%g_%g_%g', gridLow(i), gridWc(j), gridWu(k)), ...
                'lowGain', gridLow(i), 'wc', gridWc(j), ...
                'highGain', gridHigh(mod(i+j-2,numel(gridHigh))+1), 'wu', gridWu(k)); %#ok<AGROW>
        end
        if count >= cfg.weights.maxCandidates, break; end
    end
    if count >= cfg.weights.maxCandidates, break; end
end
specs = specs(1:min(numel(specs), cfg.weights.maxCandidates));

candidates = repmat(struct('label','','Wp',[],'Wu',[],'lowGain',NaN,'wc',NaN,'highGain',NaN,'wu',NaN), numel(specs), 1);
for i = 1:numel(specs)
    candidates(i).label = specs(i).label;
    candidates(i).lowGain = specs(i).lowGain;
    candidates(i).wc = specs(i).wc;
    candidates(i).highGain = specs(i).highGain;
    candidates(i).wu = specs(i).wu;
    candidates(i).Wp = localMakeWp(specs(i).lowGain, specs(i).wc, specs(i).highGain);
    candidates(i).Wu = tf(specs(i).wu);
end

weights = struct('candidates', candidates, 'selectedIndex', 1, ...
    'selected', candidates(1), 'options', opts);
save(fullfile(opts.dataDir, 'weights_v2.mat'), 'weights');
end

function Wp = localMakeWp(lowGain, wc, highGain)
if exist('makeweight','file') == 2
    try
        Wp = makeweight(lowGain, wc, highGain);
        return;
    catch
    end
end
s = tf('s');
Wp = (s/(wc/highGain) + lowGain) / (s/wc + 1);
end
