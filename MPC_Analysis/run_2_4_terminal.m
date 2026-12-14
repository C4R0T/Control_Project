%% Section 2.4 - Effect of the terminal weight P (P = 0 vs P = P_LQR)
clear; close all; clc;
p   = cw_params();
out = fullfile(p.resultsDir, '2_4');
if ~isfolder(out), mkdir(out); end

%% rho = largest closed-loop eigenvalue magnitude (stable if < 1)
% and the dominant time constant tau = -ts/ln(rho) (NaN when unstable)
St  = cw_stability_vs_N(p, [0 1], 350);
tau = -p.ts ./ log(St.rho);  tau(St.rho >= 1) = NaN;
for N = p.N_list
    fprintf('N = %3d: rho(no P) = %.5f, rho(P_LQR) = %.5f, tau = %.2f / %.2f s\n', N, ...
            St.rho(1,N), St.rho(2,N), tau(1,N), tau(2,N));
end

%% QLabs runs
Ms = {};  Is = {};
for N = p.N_list_24
    logs = {};  labels = {};
    for Ps = p.Pscale_24
        [lg, info] = cw_get_run(p, N, Ps);
        logs{end+1}   = lg;                    %#ok<SAGROW>
        labels{end+1} = pDesc(Ps);             %#ok<SAGROW>
        Ms{end+1} = cw_metrics(lg, p);         %#ok<SAGROW>
        Is{end+1} = info;                      %#ok<SAGROW>
    end
    cw_plot_runs(logs, labels, p, fullfile(out, sprintf('fig_2_4_time_N%d.png', N)));
    cw_plot_runs(logs, labels, p, fullfile(out, sprintf('fig_2_4_zoom_N%d.png', N)), [0 1.5]);
end

T = cw_metrics_table(Ms, Is);
writetable(T, fullfile(out, 'table_2_4.csv'));
disp(T(:, {'N','Pscale','stable','tFail','alphaSettle_s','convTime_s','peakTheta_p1_deg', ...
           'rise_s','settle_s','ssErr_deg','rmsDu_V','totVarU_V','peakU_V','nUactive','J'}));

%% Terminal weight and LQR gain
[Klqr, Plqr] = dlqr(p.Ad, p.Bd, p.Q, p.R);
fid = fopen(fullfile(out, 'P_matrix.txt'), 'w');
fprintf(fid, 'P_LQR (discrete Riccati solution for Ad, Bd, Q, R):\n');
fprintf(fid, '%12.4f %12.4f %12.4f %12.4f\n', Plqr');
fprintf(fid, '\nK_LQR = %s\n', num2str(Klqr, '%.4f  '));
fprintf(fid, 'max |eig(Ad - Bd K_LQR)| = %.5f\n', max(abs(eig(p.Ad - p.Bd*Klqr))));
fclose(fid);
type(fullfile(out, 'P_matrix.txt'));
fprintf('Section 2.4 results written to %s\n', out);

function s = pDesc(Ps)
if Ps == 0, s = 'no terminal cost'; else, s = 'LQR terminal cost P'; end
end
