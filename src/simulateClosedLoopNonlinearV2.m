function simResults = simulateClosedLoopNonlinearV2(Kbank, baselines, model, cfg, scenarioSet, extra)
%SIMULATECLOSEDLOOPNONLINEARV2 Nonlinear closed-loop simulations with 2DOF.

if nargin < 5 || isempty(scenarioSet), scenarioSet = 'final_test'; end
if nargin < 6, extra = struct(); end
fprintf('\n--- Simulating v2 nonlinear closed loop (%s) ---\n', scenarioSet);

controllers = localControllerCases(Kbank, baselines, scenarioSet);
if isfield(extra, 'scenarios')
    scenarios = extra.scenarios;
else
    scenarios = localScenarios(scenarioSet, cfg, model);
end

records = repmat(localEmptyRecord(), 0, 1);
metrics = repmat(localEmptyMetric(), 0, 1);
for s = 1:numel(scenarios)
    for c = 1:numel(controllers)
        [rec, met] = localRunOne(scenarios(s), controllers(c), model, cfg);
        records(end+1,1) = rec; %#ok<AGROW>
        metrics(end+1,1) = met; %#ok<AGROW>
        fprintf('  %s / %s: RMS raw %.4g, cmd %.4g, u %.4g, stable %d\n', ...
            scenarios(s).name, controllers(c).name, met.rms_tracking_error_raw, ...
            met.rms_tracking_error_command, met.rms_control, met.stable);
    end
end

tbl = struct2table(metrics);
simResults = struct('records', records, 'metrics', tbl, 'controllers', controllers, ...
    'scenarios', scenarios, 'scenarioSet', scenarioSet);
if ~strcmp(scenarioSet, 'validation_tuning') && ~strcmp(scenarioSet, 'monte_carlo')
    writetable(tbl, fullfile(cfg.tableDir, 'closed_loop_metrics_v2.csv'));
    save(fullfile(cfg.dataDir, ['closed_loop_results_v2_' scenarioSet '.mat']), 'simResults', '-v7.3');
end
end

function cases = localControllerCases(Kbank, baselines, scenarioSet)
cases = repmat(struct('name','','mode','','controllers',[],'rhoGrid',[],'method','','usePrefilter',true,'useFeedforward',true), 0, 1);
cases(end+1) = struct('name','scheduled_mu_bank_v2','mode','bank','controllers',Kbank.controllers, ...
    'rhoGrid',Kbank.rhoGrid,'method','scheduled_mu_bank','usePrefilter',true,'useFeedforward',true);
if ~strcmp(scenarioSet, 'validation_tuning') && ~strcmp(scenarioSet, 'monte_carlo')
    cases(end+1) = struct('name','scheduled_mu_bank_feedback_only','mode','bank','controllers',Kbank.controllers, ...
        'rhoGrid',Kbank.rhoGrid,'method','ablation_feedback_only','usePrefilter',false,'useFeedforward',false);
    cases(end+1) = struct('name','scheduled_mu_bank_prefilter_only','mode','bank','controllers',Kbank.controllers, ...
        'rhoGrid',Kbank.rhoGrid,'method','ablation_prefilter_only','usePrefilter',true,'useFeedforward',false);
    cases(end+1) = struct('name','scheduled_mu_bank_feedforward_only','mode','bank','controllers',Kbank.controllers, ...
        'rhoGrid',Kbank.rhoGrid,'method','ablation_feedforward_only','usePrefilter',false,'useFeedforward',true);
end
if ~isempty(baselines)
    for i = 1:numel(baselines.controllers)
        b = baselines.controllers(i);
        cases(end+1) = struct('name',b.name,'mode','fixed','controllers',b, ...
            'rhoGrid',[],'method',b.method,'usePrefilter',true,'useFeedforward',true); %#ok<AGROW>
    end
end
end

function scenarios = localScenarios(kind, cfg, model)
p = model.params;
pert = p; pert.k0=1.12*p.k0; pert.k3=0.88*p.k3; pert.c=0.85*p.c; pert.b=0.90*p.b;
switch kind
    case {'validation','validation_tuning'}
        T = 6;
        scenarios = [ ...
            localScenario('val_step',T,[0;0],@(t)0.45*(t>=0.7),@(t)0.02*sin(1.1*t),p,false); ...
            localScenario('val_sine',T,[0.1;0],@(t)0.35*sin(0.75*t),@(t)0.02*sin(1.8*t),p,false); ...
            localScenario('val_regulation',T,[0.8;-0.2],@(t)0*t,@(t)0.03*sin(0.8*t),p,false); ...
            localScenario('val_perturbed',T,[-0.6;0.25],@(t)0.25*(t>=1),@(t)0.03*sin(1.4*t),pert,false)];
    otherwise
        T = 10;
        scenarios = [ ...
            localScenario('test_larger_step',T,[0;0],@(t)0.70*(t>=0.8),@(t)0.025*sin(1.3*t),p,false); ...
            localScenario('test_sine_new_freq',T,[0.05;0],@(t)0.45*sin(0.95*t),@(t)0.02*sin(2.1*t),p,false); ...
            localScenario('test_chirp_reference',T,[0;0],@(t)0.35*sin(2*pi*(0.05*t+0.035*t.^2)),@(t)0.02*sin(1.7*t),p,false); ...
            localScenario('test_random_smooth_ref',T,[0.2;0],@(t)0.35*sin(0.43*t)+0.18*sin(1.17*t+0.3),@(t)0.03*sin(2.4*t),p,false); ...
            localScenario('test_edge_initial_condition',T,[0.95;-0.25],@(t)0*t,@(t)0.03*sin(1.1*t),p,false); ...
            localScenario('test_perturbed_disturbed',T,[-0.7;0.35],@(t)0.4*(t>=1)-0.2*(t>=6),@(t)0.05*sin(1.5*t)+0.02*sin(3.2*t),pert,false); ...
            localScenario('test_measurement_noise',T,[0.1;0],@(t)0.5*(t>=1),@(t)0.03*sin(1.9*t),p,false)];
        scenarios(end).measurementNoiseStd = 0.015;
end
end

function sc = localScenario(name,T,x0,ref,dist,params,lag)
sc = struct('name',name,'T',T,'x0',x0,'reference',ref,'disturbance',dist, ...
    'params',params,'actuatorLag',lag,'actuatorTau',0.08,'measurementNoiseStd',0);
end

function [rec, met] = localRunOne(sc, cc, model, cfg)
dt = cfg.sim.dt;
if isfield(cfg, 'mc') && strcmp(cc.method, 'monte_carlo'), dt = cfg.mc.dt; end
tGrid = (0:dt:sc.T).';
rRaw = sc.reference(tGrid);
ref = referenceCommandFilter(tGrid, rRaw, struct('enabled', cc.usePrefilter, ...
    'wn', cfg.tracking.prefilterWn, 'zeta', cfg.tracking.prefilterZeta));
uff = learnedFeedforward(ref.cmd, ref.cmdDot, ref.cmdDDot, model.theta, cc.useFeedforward);
noise = sc.measurementNoiseStd * sin(17.3*tGrid + 0.4);

ctx = struct('controllerCase',cc,'model',model,'cfg',cfg,'ref',ref,'uff',uff, ...
    'noise',noise,'disturbance',sc.disturbance,'params',sc.params,'umax',cfg.tracking.umax, ...
    'actuatorLag',sc.actuatorLag,'actuatorTau',sc.actuatorTau);
zc0 = localControllerInitialState(cc.controllers);
if sc.actuatorLag
    z0 = [sc.x0(:); 0; zc0];
else
    z0 = [sc.x0(:); zc0];
end
odeOpts = odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',0.04,'Events',@(t,z)localEvent(t,z));
stable = true; msg = "";
try
    [t,z,te] = ode45(@(t,z)localRHS(t,z,ctx), tGrid, z0, odeOpts);
    if ~isempty(te) || t(end) < 0.995*sc.T, stable=false; msg="early stop"; end
catch ME
    stable = false; msg = string(ME.message); t = tGrid(1); z = z0.';
end
sig = localSignals(t,z,ctx);
if any(~isfinite(z(:))) || max(abs(z(:,1:2)),[],'all') > 20, stable=false; end

eRaw = sig.rRaw - sig.y;
eCmd = sig.rCmd - sig.y;
met = localEmptyMetric();
met.scenario = string(sc.name); met.controller = string(cc.name); met.method = string(cc.method);
met.rms_tracking_error_raw = sqrt(mean(eRaw.^2));
met.rms_tracking_error_command = sqrt(mean(eCmd.^2));
met.rms_tracking_error_after_transient = sqrt(mean(eCmd(t > min(2,0.25*sc.T)).^2));
met.max_abs_tracking_error = max(abs(eRaw));
met.rms_control = sqrt(mean(sig.u.^2));
met.max_abs_control = max(abs(sig.u));
met.saturation_fraction = mean(abs(sig.uUnsat) >= cfg.tracking.umax);
met.settling_time = localSettlingTime(t, eRaw, sc.T);
met.overshoot = max(sig.y - max(sig.rRaw));
met.final_error = eRaw(end);
met.rho_envelope_violation = mean(sig.rho > 1.05*model.rhoTrainMax);
met.state_envelope_violation = mean(abs(sig.x1) > 1.05*model.trainingEnvelope.x1MaxAbs);
met.stable = stable; met.final_time = t(end);

rec = localEmptyRecord();
rec.scenario = sc.name; rec.controller = cc.name; rec.method = cc.method;
rec.t = t; rec.z = z; rec.x = z(:,1:2); rec.signals = sig; rec.metrics = met;
rec.stable = stable; rec.solverMessage = char(msg);
end

function dz = localRHS(t,z,ctx)
sig = localOneSignal(t,z,ctx);
if ctx.actuatorLag
    x = z(1:2); uPlant = z(3); ctrlStart = 4;
    uActDot = (sig.u - uPlant) / ctx.actuatorTau;
else
    x = z(1:2); uPlant = sig.u; ctrlStart = 3;
end
xdot = truePlantRHS(t, x, uPlant, sig.d, ctx.params);
ctrlDot = localControllerDerivatives(z(ctrlStart:end), sig.e, ctx.controllerCase);
if ctx.actuatorLag
    dz = [xdot; uActDot; ctrlDot];
else
    dz = [xdot; ctrlDot];
end
end

function sig = localOneSignal(t,z,ctx)
x = z(1:2); y = x(1);
yMeas = y + interp1(ctx.ref.t, ctx.noise, t, 'linear', 'extrap');
rRaw = interp1(ctx.ref.t, ctx.ref.raw, t, 'linear', 'extrap');
rCmd = interp1(ctx.ref.t, ctx.ref.cmd, t, 'linear', 'extrap');
uff = interp1(ctx.ref.t, ctx.uff, t, 'linear', 'extrap');
e = rCmd - yMeas;
[uFb, alpha, localU] = localControllerOutput(z, e, ctx.controllerCase, x(1)^2, ctx.actuatorLag);
uUnsat = uff + uFb;
u = max(min(uUnsat, ctx.umax), -ctx.umax);
d = ctx.disturbance(t);
sig = struct('y',y,'yMeas',yMeas,'x1',x(1),'x2',x(2),'rho',x(1)^2, ...
    'rRaw',rRaw,'rCmd',rCmd,'e',e,'uFb',uFb,'uFF',uff,'uUnsat',uUnsat,'u',u,'d',d, ...
    'alpha',alpha,'localU',localU);
end

function [uFb, alpha, localU] = localControllerOutput(z, e, cc, rho, hasLag)
if strcmp(cc.mode, 'bank')
    ctrls = cc.controllers; alpha = interpolationWeights(rho, cc.rhoGrid);
else
    ctrls = cc.controllers; alpha = 1;
end
offset = 3 + hasLag;
localU = zeros(numel(ctrls),1);
for i=1:numel(ctrls)
    cd = ctrls(i).data; nx = cd.nx;
    if nx > 0
        xi = z(offset:offset+nx-1); offset = offset + nx;
        localU(i) = cd.C*xi + cd.D*e;
    else
        localU(i) = cd.D*e;
    end
end
uFb = alpha(:).'*localU(:);
end

function ctrlDot = localControllerDerivatives(zc, e, cc)
if strcmp(cc.mode, 'bank'), ctrls = cc.controllers; else, ctrls = cc.controllers; end
ctrlDot = []; offset = 1;
for i=1:numel(ctrls)
    cd = ctrls(i).data; nx = cd.nx;
    if nx > 0
        xi = zc(offset:offset+nx-1); offset = offset + nx;
        ctrlDot = [ctrlDot; cd.A*xi + cd.B*e]; %#ok<AGROW>
    end
end
end

function zc0 = localControllerInitialState(ctrls)
zc0=[]; for i=1:numel(ctrls), zc0=[zc0; zeros(ctrls(i).data.nx,1)]; end %#ok<AGROW>
end

function sig = localSignals(t,z,ctx)
n=numel(t); fields={'y','yMeas','x1','x2','rho','rRaw','rCmd','e','uFb','uFF','uUnsat','u','d'};
for f=1:numel(fields), sig.(fields{f})=zeros(n,1); end
maxAlpha = numel(ctx.controllerCase.controllers);
sig.alpha = zeros(n, maxAlpha);
for k=1:n
    sk=localOneSignal(t(k), z(k,:).', ctx);
    for f=1:numel(fields), sig.(fields{f})(k)=sk.(fields{f}); end
    sig.alpha(k,1:numel(sk.alpha))=sk.alpha(:).';
end
end

function ts=localSettlingTime(t,e,T)
tol=max(0.03,0.05*max(abs(e))); idx=find(abs(e)>tol,1,'last');
if isempty(idx), ts=0; elseif idx==numel(t), ts=T; else, ts=t(idx+1); end
end

function [value,isterminal,direction]=localEvent(~,z)
value=20-max(abs(z(1:2))); isterminal=1; direction=-1;
end

function rec=localEmptyRecord()
rec=struct('scenario','','controller','','method','','t',[],'z',[],'x',[], ...
    'signals',[],'metrics',[],'stable',false,'solverMessage','');
end

function met=localEmptyMetric()
met=struct('scenario',"",'controller',"",'method',"",'rms_tracking_error_raw',NaN, ...
    'rms_tracking_error_command',NaN,'rms_tracking_error_after_transient',NaN, ...
    'max_abs_tracking_error',NaN,'rms_control',NaN,'max_abs_control',NaN, ...
    'saturation_fraction',NaN,'settling_time',NaN,'overshoot',NaN,'final_error',NaN, ...
    'rho_envelope_violation',NaN,'state_envelope_violation',NaN,'stable',false,'final_time',NaN);
end
