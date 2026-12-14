function T = cw_metrics_table(M, infos)
%CW_METRICS_TABLE  Collect metric structs into a table, one row per run.
rows = cell(numel(M),1);
for i = 1:numel(M)
    s = M{i};
    s.N          = infos{i}.N;
    s.Pscale     = infos{i}.Pscale;
    s.horizon_ms = 1e3*infos{i}.horizonSec;
    rows{i} = s;
end
T = struct2table([rows{:}]);
first = {'N','Pscale','horizon_ms','stable'};
T = T(:, [first, setdiff(T.Properties.VariableNames, first, 'stable')]);
end
