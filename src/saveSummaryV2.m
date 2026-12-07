function summary = saveSummaryV2(env, data, model, uncertainty, weights, Kfull, Kred, baselines, sim, mc, robustness, cfg)
%SAVESUMMARYV2 Persist v2 paper tables and compact summary JSON.

fprintf('\n--- Saving v2 summaries ---\n');
modelTbl = table(model.thetaNames, model.theta, model.trueTheta, model.theta-model.trueTheta, ...
    repmat(model.train.rmse,4,1), repmat(model.validation.rmse,4,1), repmat(model.test.rmse,4,1), ...
    'VariableNames',{'parameter','estimate','true_value','error','train_rmse','validation_rmse','test_rmse'});
writetable(modelTbl, fullfile(cfg.tableDir, 'model_summary_v2.csv'));

uncTbl = table(model.thetaNames, uncertainty.thetaNominal, uncertainty.ciLow, uncertainty.ciHigh, uncertainty.relRadius, ...
    repmat(uncertainty.validationCoverage,4,1), repmat(uncertainty.testCoverage,4,1), ...
    'VariableNames',{'parameter','nominal','ci_low','ci_high','relative_radius','validation_coverage','test_coverage'});
writetable(uncTbl, fullfile(cfg.tableDir, 'uncertainty_summary_v2.csv'));

ctrlTbl = localControllerSummary(Kfull, Kred, baselines);
writetable(ctrlTbl, fullfile(cfg.tableDir, 'controller_summary_v2.csv'));

paper = localPaperTable(mc.summary, ctrlTbl, robustness.table);
writetable(paper, fullfile(cfg.tableDir, 'paper_main_table_v2.csv'));

summary = struct('runMode',cfg.runMode,'selectedWeight',weights.selected.label, ...
    'theta',model.theta,'trueTheta',model.trueTheta,'trainRmse',model.train.rmse, ...
    'validationRmse',model.validation.rmse,'testRmse',model.test.rmse, ...
    'controllerOrdersFull',[Kfull.controllers.order], ...
    'controllerOrdersReduced',[Kred.controllers.order], ...
    'toolboxes',env.functions);
save(fullfile(cfg.dataDir, 'summary_v2.mat'), 'summary');
try, txt=jsonencode(summary,PrettyPrint=true); catch, txt=jsonencode(summary); end
fid=fopen(fullfile(cfg.resultsDir,'summary_v2.json'),'w'); fprintf(fid,'%s\n',txt); fclose(fid);
localReadme(summary, paper, robustness, cfg);
end

function ctrlTbl = localControllerSummary(Kfull,Kred,baselines)
names = ["Scheduled μ bank full"; "Scheduled μ bank reduced"];
order = [mean([Kfull.controllers.order]); mean([Kred.controllers.order])];
method = ["musyn bank"; "reduced musyn bank"];
if ~isempty(baselines)
    for i=1:numel(baselines.controllers)
        names(end+1,1)=string(baselines.controllers(i).name); %#ok<AGROW>
        order(end+1,1)=baselines.controllers(i).order; %#ok<AGROW>
        method(end+1,1)=string(baselines.controllers(i).method); %#ok<AGROW>
    end
end
ctrlTbl=table(names,method,order,'VariableNames',{'controller','method','controller_order'});
end

function paper = localPaperTable(mcSummary, ctrlTbl, robustTbl)
controllers = string(mcSummary.controller);
n=numel(controllers);
order=NaN(n,1); robustStab=false(n,1); robustPerf=false(n,1);
for i=1:n
    c=controllers(i);
    if contains(c,"scheduled_mu_bank_v2_full")
        idx=find(contains(string(ctrlTbl.controller),"full"),1);
        if ~isempty(idx), order(i)=ctrlTbl.controller_order(idx); end
        robustStab(i)=all(robustTbl.robust_stability_pass);
        robustPerf(i)=all(robustTbl.robust_performance_pass);
    elseif contains(c,"scheduled")
        idx=find(contains(string(ctrlTbl.controller),"reduced"),1);
        if ~isempty(idx), order(i)=ctrlTbl.controller_order(idx); end
        robustStab(i)=all(robustTbl.robust_stability_pass);
        robustPerf(i)=all(robustTbl.robust_performance_pass);
    else
        idx=find(contains(lower(string(ctrlTbl.controller)), lower(c)),1);
        if ~isempty(idx), order(i)=ctrlTbl.controller_order(idx); end
    end
end
paper=table(controllers, mcSummary.median_rms_tracking, mcSummary.p90_rms_tracking, ...
    mcSummary.median_rms_control, mcSummary.saturation_fraction, mcSummary.success_rate, ...
    order, robustStab, robustPerf, ...
    'VariableNames',{'controller','median_rms_tracking','p90_rms_tracking','median_rms_control', ...
    'saturation_fraction','success_rate','controller_order','robust_stability_pass','robust_performance_pass'});
end

function localReadme(summary, paper, robustness, cfg)
fid=fopen(fullfile(cfg.rootDir,'README_v2.md'),'w');
fprintf(fid,'# V2: learned uncertain qLPV model + gridded gain-scheduled μ-controller bank\n\n');
fprintf(fid,'## What changed from v1\n\n');
fprintf(fid,'V2 preserves the v1 pipeline and adds independent train/validation/test data, noisy derivative estimation, validation-calibrated uncertainty, explicit tracking generalized plants, reference command filtering, learned nominal feedforward, validation weight tuning, controller reduction, frozen-time scheduled analysis, and Monte Carlo nonlinear validation.\n\n');
fprintf(fid,'The v1 derivative fit was too easy because the benchmark has an exact qLPV representation with `rho=x1^2`, and the oracle setting can use true derivatives. V2 keeps oracle mode as a sanity check but uses noisy mode for the main design.\n\n');
fprintf(fid,'## Data modes\n\n- `oracle`: clean states and true derivatives.\n- `noisy`: independent train/validation/test trajectories, measurement noise, disturbance, estimated derivatives.\n- `mismatch`: noisy data with actuator lag/friction support for model-mismatch studies.\n\n');
fprintf(fid,'## Model and uncertainty\n\nThe main model remains `x2dot = theta1*x1 + theta2*(rho*x1) + theta3*x2 + theta4*u`, `rho=x1^2`. Bootstrap intervals are expanded and calibrated until validation prediction residual coverage reaches the target when possible.\n\n');
fprintf(fid,'## Tracking structure\n\nControllers map tracking error to feedback control, `u_fb = K(r_cmd-y)`. V2 can use a smooth reference command filter and learned nominal feedforward `u_ff`; reported ablations distinguish feedback-only from prefilter/feedforward-assisted performance.\n\n');
fprintf(fid,'## Controller synthesis and reduction\n\nLocal gridded μ synthesis is performed on frozen `rho` plants. The controller bank blends local outputs, not state matrices. Full-order and reduced-order banks are saved separately.\n\n');
fprintf(fid,'Selected weight profile: `%s`.\n\n', summary.selectedWeight);
fprintf(fid,'Full controller orders: `%s`.\n\n', mat2str(summary.controllerOrdersFull));
fprintf(fid,'Reduced controller orders: `%s`.\n\n', mat2str(summary.controllerOrdersReduced));
fprintf(fid,'## Robustness interpretation\n\nFor `robstab` and `robustperf`, lower-bound margin greater than 1 is treated as certified pass, upper-bound margin below 1 as certified fail, and bounds containing 1 as indeterminate. Frozen-grid robust evidence and Monte Carlo validation are not a formal nonlinear global certificate.\n\n');
fprintf(fid,'## Main table\n\nSee `results_v2/tables/paper_main_table_v2.csv`.\n\n');
fprintf(fid,'## Commands\n\n```bash\nmatlab -batch "run(''tests/run_smoke_tests_v2.m'')"\nmatlab -batch "run_all_v2"\n```\n\n');
fprintf(fid,'## Known limitations\n\n- This is still not a formal global LPV μ theorem.\n- Scheduled bank interpolation is practical but not a proof of global LPV stability.\n- Feedforward improves tracking and must be distinguished from feedback-only performance.\n- `robustperf` at frozen grid points is not a nonlinear global certificate.\n- Noisy derivative estimation is sensitive to filtering.\n- If PID wins some nominal tracking metrics, that is reported rather than hidden.\n');
fclose(fid);
end
