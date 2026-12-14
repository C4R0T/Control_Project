function cw_save_qlabs_run(N, Pscale)
%CW_SAVE_QLABS_RUN  Save the run just finished as data/N<N>_P<Pscale>.mat,
%   with t = 0 when balance engaged and p.Tsim seconds kept.

p = cw_params();
R = MPC_Pendulum('log');
if ~isfield(R, 't') || isnan(R.t0)
    error('No balanced run in the log. Was the pendulum lifted?');
end

keep = R.t >= R.t0 & R.t < R.t0 + p.Tsim;
lg.t  = R.t(keep) - R.t0;
lg.x  = R.x(keep,:);
lg.u  = R.u(keep);
lg.r  = R.r(keep);
lg.solveTime = R.solveTime(keep);
lg.flag      = R.flag(keep);
lg.wall      = R.wall(keep) - R.wall(find(keep, 1));           % wall-clock (s)
lg.failed    = R.failed;
lg.tFail     = NaN;
if R.failed
    iFail = find(~R.enabled(keep), 1);
    lg.tFail = lg.t(iFail);
    lg.u(iFail:end) = NaN;                     % metrics ignore samples after a fall
end
lg.du = [lg.u(1); diff(lg.u)];
if lg.t(end) < p.Tsim - 0.1 && ~R.failed
    warning('Run is only %.1f s long after engaging (p.Tsim = %g s).', lg.t(end), p.Tsim);
end

info = struct('N', N, 'Pscale', Pscale, 'horizonSec', N*p.ts);
if ~isfolder(p.dataDir), mkdir(p.dataDir); end
f = fullfile(p.dataDir, [cw_run_name(N, Pscale) '.mat']);
save(f, 'lg', 'info');
fprintf('Saved %s (%.1f s, failed = %d, mean solve %.2f ms)\n', ...
        f, lg.t(end), lg.failed, 1e3*mean(lg.solveTime, 'omitnan'));
end
