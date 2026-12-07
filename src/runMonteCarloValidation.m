function mc = runMonteCarloValidation(Kred, Kfull, baselines, model, cfg)
%RUNMONTECARLOVALIDATION Nonlinear Monte Carlo comparison.

fprintf('\n--- Running Monte Carlo validation (N=%d) ---\n', cfg.mc.N);
rng(cfg.mc.seed);
scenarios = repmat(localScenario(), cfg.mc.N, 1);
for i=1:cfg.mc.N
    scenarios(i) = localRandomScenario(i, model, cfg);
end

extra = struct('scenarios', scenarios);
simRed = simulateClosedLoopNonlinearV2(Kred, baselines, model, cfg, 'monte_carlo', extra);
allMetrics = simRed.metrics;
if ~isempty(Kfull)
    simFull = simulateClosedLoopNonlinearV2(Kfull, [], model, cfg, 'monte_carlo', extra);
    tblFull = simFull.metrics;
    tblFull.controller(:) = "scheduled_mu_bank_v2_full";
    allMetrics = [allMetrics; tblFull];
end

cases = localCasesTable(scenarios);
summary = localSummary(allMetrics);
writetable(allMetrics, fullfile(cfg.tableDir, 'monte_carlo_cases.csv'));
writetable(cases, fullfile(cfg.tableDir, 'monte_carlo_case_definitions.csv'));
writetable(summary, fullfile(cfg.tableDir, 'monte_carlo_summary.csv'));
mc = struct('metrics', allMetrics, 'summary', summary, 'scenarios', scenarios);
save(fullfile(cfg.dataDir, 'monte_carlo_validation.mat'), 'mc', '-v7.3');
localPlots(allMetrics, summary, cfg);
end

function sc = localRandomScenario(i, model, cfg)
p = model.params;
pert = p;
scale = 1 + 0.20*(2*rand(1,5)-1);
pert.m=p.m*scale(1); pert.k0=p.k0*scale(2); pert.k3=p.k3*scale(3); pert.c=p.c*scale(4); pert.b=p.b*scale(5);
amp = 0.2 + 0.55*rand;
freq = 0.25 + 0.85*rand;
typ = randi(4);
phase = 2*pi*rand;
switch typ
    case 1
        ref = @(t) amp*(t>=0.7+0.6*rand);
        refName = "step";
    case 2
        ref = @(t) amp*sin(freq*t + phase);
        refName = "sine";
    case 3
        ref = @(t) amp*sin(2*pi*(0.03*t + 0.025*t.^2) + phase);
        refName = "chirp";
    otherwise
        ref = @(t) 0.6*amp*sin(freq*t+phase) + 0.4*amp*sin(1.7*freq*t+0.4);
        refName = "smooth_random";
end
distAmp = 0.01 + 0.05*rand;
distFreq = 0.6 + 2*rand;
noise = 0.003 + 0.018*rand;
x0 = [1.0*(2*rand-1); 0.8*(2*rand-1)];
sc = localScenario();
sc.name = sprintf('mc_%03d_%s', i, refName);
sc.T = cfg.mc.T; sc.x0 = x0; sc.reference = ref;
sc.disturbance = @(t) distAmp*sin(distFreq*t + phase);
sc.params = pert; sc.actuatorLag = rand < 0.25; sc.actuatorTau = 0.05 + 0.08*rand;
sc.measurementNoiseStd = noise; sc.refType = refName;
end

function sc = localScenario()
sc = struct('name','','T',8,'x0',[0;0],'reference',@(t)0*t,'disturbance',@(t)0*t, ...
    'params',struct('m',1,'k0',1,'k3',3,'c',0.25,'b',1,'umax',8,'applySaturation',false), ...
    'actuatorLag',false,'actuatorTau',0.08,'measurementNoiseStd',0,'refType',"");
end

function cases = localCasesTable(scenarios)
n=numel(scenarios); name=strings(n,1); refType=strings(n,1); x10=zeros(n,1); x20=zeros(n,1);
for i=1:n
    name(i)=string(scenarios(i).name); refType(i)=string(scenarios(i).refType);
    x10(i)=scenarios(i).x0(1); x20(i)=scenarios(i).x0(2);
end
cases=table(name,refType,x10,x20,'VariableNames',{'case','reference_type','x1_0','x2_0'});
end

function summary = localSummary(T)
names = unique(string(T.controller),'stable');
rows = repmat(struct(), numel(names),1);
for i=1:numel(names)
    idx = string(T.controller)==names(i);
    e = T.rms_tracking_error_raw(idx); u = T.rms_control(idx);
    rows(i).controller = names(i);
    rows(i).success_rate = mean(T.stable(idx));
    rows(i).median_rms_tracking = median(e,'omitnan');
    rows(i).mean_rms_tracking = mean(e,'omitnan');
    rows(i).p90_rms_tracking = prctile(e,90);
    rows(i).worst_rms_tracking = max(e);
    rows(i).median_rms_control = median(u,'omitnan');
    rows(i).saturation_fraction = mean(T.saturation_fraction(idx),'omitnan');
    rows(i).envelope_violations = sum(T.rho_envelope_violation(idx)>0);
    rows(i).solver_failures = sum(~T.stable(idx));
end
summary = struct2table(rows);
end

function localPlots(T, summary, cfg)
f=figure('Visible','off','Color','w');
boxchart(categorical(string(T.controller)), T.rms_tracking_error_raw); grid on;
ylabel('RMS tracking error'); title('Monte Carlo RMS tracking distribution'); xtickangle(20);
util_savefig(f, fullfile(cfg.figDir, 'monte_carlo_rms_boxplot'));
util_savefig(f, fullfile(cfg.figDir, 'monte_carlo_boxplots_v2'));
close(f);

f=figure('Visible','off','Color','w');
bar(categorical(string(summary.controller)), summary.success_rate); ylim([0 1.05]); grid on;
ylabel('success rate'); title('Monte Carlo success rate'); xtickangle(20);
util_savefig(f, fullfile(cfg.figDir, 'monte_carlo_success_rate'));
close(f);

f=figure('Visible','off','Color','w');
gscatter(T.rms_tracking_error_raw, T.rms_control, string(T.controller)); grid on;
xlabel('RMS tracking'); ylabel('RMS control'); title('Monte Carlo tracking/control tradeoff');
util_savefig(f, fullfile(cfg.figDir, 'monte_carlo_tracking_vs_control'));
close(f);
end
