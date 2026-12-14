function [lg, info] = cw_get_run(p, N, Pscale)
%CW_GET_RUN  Load the recorded QLabs run data/N<N>_P<Pscale>.mat.

f = fullfile(p.dataDir, [cw_run_name(N, Pscale) '.mat']);
if ~isfile(f)
    error('No recording %s.\nRecord it with qlabs_run(''start'', %d, %g).', f, N, Pscale);
end
S = load(f);
lg = S.lg;
info = S.info;
end
