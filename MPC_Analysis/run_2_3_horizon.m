%% Section 2.3 - Effect of the prediction horizon N (P = P_LQR)
p   = cw_params();
out = fullfile(p.resultsDir, '2_3');
if ~isfolder(out), mkdir(out); end

%% stability of the unconstrained MPC law against N, without / with P
St = cw_stability_vs_N(p, [0 1], 350, fullfile(out, 'fig_2_3_stability_vs_N.png'));
fprintf('Without terminal cost the MPC needs N >= %d (%.0f ms) to be stable\n', ...
        St.Nmin(1), 1e3*St.Nmin(1)*p.ts);
fprintf('With P = P_LQR, rho = %.5f for every N\n\n', St.rho(2,1));

%% QLabs runs
Ms = {};  Is = {};  logs = {};  labels = {};
for N = p.N_list
    [lg, info] = cw_get_run(p, N, 1);
    logs{end+1}   = lg;                                          %#ok<SAGROW>
    labels{end+1} = sprintf('N = %d (%.0f ms)', N, 1e3*N*p.ts); %#ok<SAGROW>
    Ms{end+1} = cw_metrics(lg, p);                               %#ok<SAGROW>
    Is{end+1} = info;                                            %#ok<SAGROW>
end
cw_plot_runs(logs, labels, p, fullfile(out, 'fig_2_3_time_P1.png'));
cw_plot_runs(logs, labels, p, fullfile(out, 'fig_2_3_zoom_P1.png'), p.ref.t_on + [-0.2 1.5]);

T = cw_metrics_table(Ms, Is);
writetable(T, fullfile(out, 'table_2_3.csv'));
disp(T(:, {'N','alphaSettle_s','rise_s','settle_s','overshoot_pct','undershoot_pct', ...
           'ssErr_deg','rmsU_V','peakU_V','nUactive','nDuActive','J', ...
           'solveMean_ms','solveP95_ms'}));
fprintf('Section 2.3 results written to %s\n', out);
