function name = cw_run_name(N, Pscale)
%CW_RUN_NAME  Run id, e.g. N50_P1 (P = P_LQR) or N50_P0 (no terminal cost).
name = sprintf('N%d_P%s', N, strrep(num2str(Pscale), '.', 'p'));
end
