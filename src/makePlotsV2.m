function figs = makePlotsV2(data, model, uncertainty, weights, Kfull, Kred, simResults, mc, robustness, frozen, cfg)
%MAKEPLOTSV2 Paper-ready v2 figures and aliases.

fprintf('\n--- Making v2 paper-ready plots ---\n');
figs = strings(0,1);
figs(end+1) = localDataCoverage(data, cfg); %#ok<AGROW>
figs(end+1) = localDerivative(data, cfg); %#ok<AGROW>
figs(end+1) = localQlpv(model, cfg); %#ok<AGROW>
figs(end+1) = localUncertainty(model, uncertainty, cfg); %#ok<AGROW>
figs(end+1) = localWeightSweep(weights, cfg); %#ok<AGROW>
figs(end+1) = localOrder(Kfull, Kred, cfg); %#ok<AGROW>
figs(end+1) = localSynthesis(Kfull, Kred, cfg); %#ok<AGROW>
figs(end+1) = localFrozen(frozen, cfg); %#ok<AGROW>
figs(end+1) = localTracking(simResults, cfg); %#ok<AGROW>
figs(end+1) = localControl(simResults, cfg); %#ok<AGROW>
figs(end+1) = localMonteCarlo(mc, cfg); %#ok<AGROW>
figs(end+1) = localRobust(robustness, cfg); %#ok<AGROW>
figs(end+1) = localAblation(simResults, cfg); %#ok<AGROW>
save(fullfile(cfg.dataDir, 'figure_files_v2.mat'), 'figs');
end

function file = localDataCoverage(data,cfg)
sets={'train','validation','test'}; C=lines(3);
f=figure('Visible','off','Color','w'); tiledlayout(f,2,2,'TileSpacing','compact');
for pane=1:4, nexttile; hold on; grid on; end
for s=1:3
    [rho,x2,u,x1]=localStack(data.(sets{s}));
    nexttile(1); scatter(rho,x2,4,C(s,:),'filled','MarkerFaceAlpha',0.20);
    nexttile(2); scatter(rho,u,4,C(s,:),'filled','MarkerFaceAlpha',0.20);
    nexttile(3); histogram(x1,35,'DisplayStyle','stairs','EdgeColor',C(s,:));
    nexttile(4); histogram(rho,35,'DisplayStyle','stairs','EdgeColor',C(s,:));
end
nexttile(1); xlabel('rho'); ylabel('x2'); title('rho-x2 coverage'); legend(sets,'Location','best');
nexttile(2); xlabel('rho'); ylabel('u'); title('rho-u coverage');
nexttile(3); xlabel('x1'); ylabel('count'); title('position coverage');
nexttile(4); xlabel('rho'); ylabel('count'); title('scheduling coverage');
file=fullfile(cfg.figDir,'data_coverage_v2'); util_savefig(f,file); close(f);
end

function file = localDerivative(data,cfg)
tr=data.validation(1);
f=figure('Visible','off','Color','w'); tiledlayout(f,2,1,'TileSpacing','compact');
nexttile; plot(tr.t,tr.xdot_true(:,2),'k',tr.t,tr.xdot_est(:,2),'r--'); grid on;
ylabel('x2dot'); legend({'true','estimated'},'Location','best'); title('Derivative estimation');
nexttile; plot(tr.t,tr.xdot_est(:,2)-tr.xdot_true(:,2)); grid on; xlabel('time (s)'); ylabel('error');
file=fullfile(cfg.figDir,'derivative_estimation_v2'); util_savefig(f,file); close(f);
end

function file = localQlpv(model,cfg)
f=figure('Visible','off','Color','w'); tiledlayout(f,1,3,'TileSpacing','compact');
idx=round(linspace(1,numel(model.validation.x2dotTarget),min(2500,numel(model.validation.x2dotTarget))));
nexttile; scatter(model.validation.x2dotTarget(idx),model.validation.x2dotPred(idx),5,'filled','MarkerFaceAlpha',0.25); grid on;
xlabel('target x2dot'); ylabel('predicted x2dot'); title('qLPV derivative fit');
nexttile; scatter(model.validation.aux.rho(idx),model.validation.residual(idx),5,'filled','MarkerFaceAlpha',0.25); grid on;
xlabel('rho'); ylabel('residual'); title('residual vs rho');
nexttile; stem(0:numel(model.residualAutocorr)-1,model.residualAutocorr,'filled'); grid on;
xlabel('lag'); ylabel('autocorr'); title('residual autocorrelation');
file=fullfile(cfg.figDir,'qlpv_fit_v2'); util_savefig(f,file); close(f);
end

function file = localUncertainty(model,unc,cfg)
f=figure('Visible','off','Color','w'); tiledlayout(f,1,2,'TileSpacing','compact');
nexttile; errorbar(1:numel(model.theta),model.theta,model.theta-unc.ciLow,unc.ciHigh-model.theta,'o'); hold on;
plot(1:numel(model.theta),model.trueTheta,'kx','LineWidth',1.3); grid on;
xticks(1:numel(model.theta)); xticklabels(model.thetaNames); xtickangle(15); title('Calibrated intervals');
nexttile; bar(categorical(model.thetaNames),unc.relRadius); grid on; ylabel('relative radius');
title(sprintf('coverage val/test %.1f%% / %.1f%%',100*unc.validationCoverage,100*unc.testCoverage));
file=fullfile(cfg.figDir,'uncertainty_coverage_v2'); util_savefig(f,file); close(f);
end

function file = localWeightSweep(weights,cfg)
if isfield(weights,'sweep'), T=weights.sweep; else, T=readtable(fullfile(cfg.tableDir,'weight_sweep_summary.csv')); end
f=figure('Visible','off','Color','w');
scatter(T.mean_rms_tracking,T.mean_rms_control,45,T.score,'filled'); grid on; colorbar;
hold on; scatter(T.mean_rms_tracking(1),T.mean_rms_control(1),120,'kp','filled');
xlabel('validation RMS tracking'); ylabel('validation RMS control'); title('Weight sweep Pareto');
file=fullfile(cfg.figDir,'weight_sweep_pareto_v2'); util_savefig(f,file); close(f);
end

function file = localOrder(Kfull,Kred,cfg)
full=[Kfull.controllers.order].'; red=[Kred.controllers.order].';
f=figure('Visible','off','Color','w'); bar([full red]); grid on;
xlabel('grid index'); ylabel('controller order'); legend({'full','reduced'},'Location','best'); title('Controller order reduction');
file=fullfile(cfg.figDir,'controller_order_reduction_v2'); util_savefig(f,file);
util_savefig(f,fullfile(cfg.figDir,'controller_order_before_after')); close(f);
end

function file = localSynthesis(Kfull,Kred,cfg)
f=figure('Visible','off','Color','w');
plot(Kfull.rhoGrid,Kfull.summary.CLperf,'o-','LineWidth',1.2); hold on;
if isfield(Kred,'summary') && ismember('CLperf',Kred.summary.Properties.VariableNames)
    plot(Kred.rhoGrid,Kred.summary.CLperf,'s--','LineWidth',1.2);
end
grid on; xlabel('rho'); ylabel('reported CLperf'); legend({'full','reduced'},'Location','best');
title('Local synthesis performance');
file=fullfile(cfg.figDir,'local_synthesis_performance_v2'); util_savefig(f,file); close(f);
end

function file = localFrozen(frozen,cfg)
T=frozen.table;
f=figure('Visible','off','Color','w'); tiledlayout(f,1,2,'TileSpacing','compact');
nexttile; plot(T.rho,T.max_real_pole,'LineWidth',1.2); grid on; xlabel('rho'); ylabel('max Re pole');
nexttile; plot(T.rho,T.sensitivity_peak,'LineWidth',1.2); hold on; plot(T.rho,T.complementary_peak,'LineWidth',1.2); grid on;
xlabel('rho'); ylabel('norm'); legend({'S','T'},'Location','best');
file=fullfile(cfg.figDir,'frozen_scheduled_analysis_v2'); util_savefig(f,file); close(f);
end

function file = localTracking(sim,cfg)
rec=localPickRecord(sim,'test_larger_step');
f=figure('Visible','off','Color','w'); hold on; grid on;
if ~isempty(rec)
    plot(rec(1).t,rec(1).signals.rRaw,'k--','LineWidth',1.2);
    plot(rec(1).t,rec(1).signals.rCmd,'k:','LineWidth',1.2);
    for i=1:numel(rec), plot(rec(i).t,rec(i).signals.y,'LineWidth',1.1); end
    legend([{'raw reference','command reference'}, {rec.controller}], 'Interpreter','none','Location','bestoutside');
end
xlabel('time (s)'); ylabel('y'); title('Nonlinear final-test tracking');
file=fullfile(cfg.figDir,'nonlinear_tracking_v2'); util_savefig(f,file); close(f);
end

function file = localControl(sim,cfg)
rec=localPickRecord(sim,'test_larger_step');
f=figure('Visible','off','Color','w'); hold on; grid on;
for i=1:numel(rec), plot(rec(i).t,rec(i).signals.u,'LineWidth',1.1); end
yline(cfg.tracking.umax,'k--'); yline(-cfg.tracking.umax,'k--');
legend({rec.controller},'Interpreter','none','Location','bestoutside');
xlabel('time (s)'); ylabel('u'); title('Control effort with saturation limits');
file=fullfile(cfg.figDir,'control_effort_v2'); util_savefig(f,file); close(f);
end

function file = localMonteCarlo(mc,cfg)
T=mc.metrics;
f=figure('Visible','off','Color','w'); tiledlayout(f,1,2,'TileSpacing','compact');
nexttile; boxchart(categorical(string(T.controller)),T.rms_tracking_error_raw); grid on; xtickangle(20); ylabel('RMS tracking');
nexttile; boxchart(categorical(string(T.controller)),T.rms_control); grid on; xtickangle(20); ylabel('RMS control');
file=fullfile(cfg.figDir,'monte_carlo_boxplots_v2'); util_savefig(f,file);
util_savefig(f,fullfile(cfg.figDir,'monte_carlo_rms_boxplot')); close(f);
end

function file = localRobust(rob,cfg)
T=rob.table;
f=figure('Visible','off','Color','w'); plot(T.rho,T.robust_stability_lower,'o-',T.rho,T.robust_performance_lower,'s-','LineWidth',1.2);
yline(1,'k--'); grid on; xlabel('rho'); ylabel('lower-bound margin'); legend({'stability','performance','threshold'},'Location','best');
title('Robust margins: lower bound > 1 certifies pass');
file=fullfile(cfg.figDir,'robustness_bounds_v2'); util_savefig(f,file); close(f);
end

function file = localAblation(sim,cfg)
T=sim.metrics; mask=contains(string(T.controller),'scheduled_mu_bank');
Ta=T(mask,:);
controllers=unique(string(Ta.controller),'stable'); vals=zeros(numel(controllers),1);
for i=1:numel(controllers), vals(i)=mean(Ta.rms_tracking_error_raw(string(Ta.controller)==controllers(i)),'omitnan'); end
f=figure('Visible','off','Color','w'); bar(categorical(controllers),vals); grid on; xtickangle(20);
ylabel('mean RMS tracking'); title('2DOF ablation for scheduled bank');
file=fullfile(cfg.figDir,'ablation_2dof_v2'); util_savefig(f,file); close(f);
end

function rec=localPickRecord(sim,scenario)
mask=arrayfun(@(r)strcmp(r.scenario,scenario),sim.records);
rec=sim.records(mask);
end

function [rho,x2,u,x1]=localStack(trajs)
rho=[]; x2=[]; u=[]; x1=[];
for k=1:numel(trajs)
    rho=[rho;trajs(k).rho(:)]; x2=[x2;trajs(k).x_meas(:,2)]; u=[u;trajs(k).u(:)]; x1=[x1;trajs(k).x_meas(:,1)]; %#ok<AGROW>
end
end
