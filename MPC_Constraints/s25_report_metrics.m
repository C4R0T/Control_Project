function T = s25_report_metrics()
%S25_REPORT_METRICS Reproduce the Section 2.5 tracking and activation table.
% Run after s25_analyse. Limits and sample times come from the all-runs CSV,
% including the existing team recording B0. All times except wall_elapsed_s
% are simulation seconds from first balance engagement. u_k0_V ... u_k9_V
% are the first ten applied MPC commands, starting at t = 0.
%
% As in s25_metrics, valid samples have a finite command and finite state.
% Delta u(0) = u(0) - 0. A limit is active if |value| >= limit - 0.001.
% First spans count consecutive active samples from the first hit, times Ts.
% A limit that never activates has NaN first-hit time and span.
% Phase percentages use valid samples before, during and after the recorded
% 30-degree pulse (nominally [0,3), [3,7), [7,10) s). Empty phases have
% count zero and NaN percentages. Step RMSE uses unsmoothed theta minus r.
% alpha_fail_deg uses the first disabled state, even though its command
% is NaN. Full-run activation statistics exclude that sample.

here = fileparts(mfilename('fullpath'));
out = fullfile(here,'results','2_5');
runs = readtable(fullfile(out,'table_2_5_all_runs.csv'),'TextType','string');
rows = cell(height(runs),1);
tol = 1e-3;
for j = 1:height(runs)
    run = runs(j,:);
    id = run.runID;
    file = id + ".mat";
    if id == "B0_baseline", file = "B0_baseline_N50_P1.mat"; end
    S = load(fullfile(here,'data',file),'lg','info');
    L = S.lg;
    if isfield(S.info,'runID')
        assert(strcmp(S.info.runID,id) && S.info.umax == run.umax_V && ...
            S.info.dumax == run.dumax_V_per_sample,'Inconsistent limits for %s',id);
    end
    ts = run.Ts;
    t = L.t(:);
    u = L.u(:);
    r = L.r(:);
    assert(abs(t(1)) < 1e-9 && all(abs(diff(t)-ts) < 1e-9), ...
        'Unexpected sampling times for %s',id);
    du = [u(1);diff(u)];
    valid = isfinite(u) & all(isfinite(L.x),2);
    activeU = valid & abs(u) >= run.umax_V - tol;
    activeDu = valid & abs(du) >= run.dumax_V_per_sample - tol;
    assert(nnz(activeU) == run.nU_active && nnz(activeDu) == run.nDu_active, ...
        'Activation counts differ from all-runs CSV for %s',id);

    m.runID = id;
    m.umax_V = run.umax_V;
    m.dumax_V_per_sample = run.dumax_V_per_sample;
    m.n_valid = nnz(valid);
    m.wall_elapsed_s = L.wall(end) - L.wall(1);
    m.alpha0_deg = rad2deg(L.x(1,2));
    m.tFail_s = L.tFail;
    m.alpha_fail_deg = NaN;
    if L.failed
        k = find(abs(t-L.tFail) < ts/2,1);
        assert(~isempty(k),'Missing failure state for %s',id);
        m.alpha_fail_deg = rad2deg(L.x(k,2));
    end
    [m.first_u_hit_s,m.first_u_span_s] = firstSpan(activeU,ts);
    [m.first_du_hit_s,m.first_du_span_s] = firstSpan(activeDu,ts);

    step = abs(r-deg2rad(30)) < 1e-9;
    assert(all(step | abs(r) < 1e-9),'Unexpected reference for %s',id);
    pre = ~step & cumsum(step) == 0;
    post = ~step & ~pre;
    phases = [pre step post];
    names = {'pre','step','post'};
    for a = 1:numel(names)
        mask = valid & phases(:,a);
        n = nnz(mask);
        m.(['n_' names{a}]) = n;
        m.(['pctU_' names{a}]) = 100*nnz(activeU & mask)/n;
        m.(['pctDu_' names{a}]) = 100*nnz(activeDu & mask)/n;
    end
    idx = valid & step;
    errorDeg = rad2deg(L.x(idx,1)-r(idx));
    m.theta_step_rmse_deg = sqrt(mean(errorDeg.^2));
    for k = 0:9
        m.(sprintf('u_k%d_V',k)) = NaN;
        if k < numel(u), m.(sprintf('u_k%d_V',k)) = u(k+1); end
    end
    m.u_last_valid_V = u(find(valid,1,'last'));
    rows{j} = m;
end
T = struct2table(vertcat(rows{:}));
writetable(T,fullfile(out,'table_2_5_activation.csv'));
end

function [onset,span] = firstSpan(active,ts)
first = find(active,1);
if isempty(first)
    onset = NaN;
    span = NaN;
    return
end
onset = (first-1)*ts;
span = (find(~[active(first:end);false],1)-1)*ts;
end
