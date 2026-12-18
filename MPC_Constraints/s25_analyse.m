%% Section 2.5 post-processing: run after recording QLabs experiments.
clear; clc; close all;
here=fileparts(mfilename('fullpath')); addpath(here);
p=cw_params(); dataDir=p.dataDir; outDir=fullfile(p.resultsDir,'2_5');
if ~isfolder(outDir), mkdir(outDir); end
files=dir(fullfile(dataDir,'*.mat'));
logs={}; infos={}; labels={}; metrics={};
for i=1:numel(files)
    S=load(fullfile(files(i).folder,files(i).name));
    if ~isfield(S,'lg') || ~isfield(S,'info'), continue; end
    I=S.info; L=S.lg;
    if ~isfield(I,'runID')
        % Existing N50_P1 team recording used as the baseline reference.
        I.runID='B0_baseline'; I.N=50; I.Pscale=1; I.umax=5; I.dumax=10;
        I.Ts=p.ts; I.reference_deg=p.ref.amp_deg; I.step_on_s=p.ref.t_on;
        I.step_off_s=p.ref.t_off; I.Tsim=p.Tsim;
    end
    if ~isfield(I,'umax') || ~isfield(I,'dumax'), warning('Skipping %s: missing constraint metadata.',files(i).name); continue; end
    if ~isfield(I,'Ts'), I.Ts=p.ts; end
    if ~isfield(I,'reference_deg'), I.reference_deg=p.ref.amp_deg; end
    if ~isfield(I,'step_on_s'), I.step_on_s=p.ref.t_on; end
    if ~isfield(I,'step_off_s'), I.step_off_s=p.ref.t_off; end
    if ~isfield(I,'Tsim'), I.Tsim=p.Tsim; end
    if ~isfield(L,'failed'), L.failed=false; end
    if ~isfield(L,'tFail'), L.tFail=NaN; end
    logs{end+1}=L; infos{end+1}=I; labels{end+1}=char(I.runID); %#ok<SAGROW>
    metrics{end+1}=s25_metrics(L,I,p); %#ok<SAGROW>
    % One four-panel evidence figure per run.
    s25_plot_runs({L},{I},{char(I.runID)},fullfile(outDir,[char(I.runID) '_evidence.png']),char(I.runID));
end
if isempty(metrics), error('No Section 2.5 run files found in %s.',dataDir); end
T=struct2table([metrics{:}]);
writetable(T,fullfile(outDir,'table_2_5_all_runs.csv'));
% Comparison plots: baseline + all runs in each study group.
groups={'magnitude','rate','combined'};
for g=1:numel(groups)
    ix=find(strcmp(T.study,groups{g}));
    if isempty(ix), continue; end
    base=find(strcmp(T.study,'baseline'),1);
    if ~isempty(base), ix=[base; ix(:)]; end
    s25_plot_runs(logs(ix),infos(ix),labels(ix), ...
        fullfile(outDir,['fig_2_5_' groups{g} '.png']),['Section 2.5 - ' groups{g} ' constraints']);
end
% Compact key-metric table for quick review / report insertion later.
keep={'runID','study','umax_V','dumax_V_per_sample','stable','operationally_feasible', ...
    'theta_settle_s','theta_overshoot_pct','alpha_peak_abs_deg','alpha_rms_deg', ...
    'u_peak_abs_V','u_rms_V','du_peak_abs_V_per_sample','du_rms_V_per_sample', ...
    'nU_active','pctU_active','nDu_active','pctDu_active','nU_violations','nDu_violations','nSolverFail'};
writetable(T(:,keep),fullfile(outDir,'table_2_5_key_metrics.csv'));
fprintf('\nSection 2.5 analysis complete. Results: %s\n',outDir);
disp(T(:,keep));
