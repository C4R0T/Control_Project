function S = cw_stability_vs_N(p, Pscales, Nmax, fileOut)
%CW_STABILITY_VS_N  Largest closed-loop eigenvalue magnitude rho of the
%   unconstrained MPC law u = -K_N x against N, for terminal weights
%   Pscales*P_LQR. K_N comes from N steps of the Riccati recursion.
%   Stable if rho < 1; S.Nmin is the shortest stable horizon.

A = p.Ad;  B = p.Bd;  Q = p.Q;  R = p.R;
[~, Plqr] = dlqr(A, B, Q, R);

S.N       = 1:Nmax;
S.Pscales = Pscales;
S.rho     = nan(numel(Pscales), Nmax);
S.Nmin    = nan(1, numel(Pscales));
for i = 1:numel(Pscales)
    X = Pscales(i)*Plqr;                       % terminal weight
    for N = 1:Nmax
        K = (R + B'*X*B) \ (B'*X*A);           % first-step gain of horizon N
        X = Q + A'*X*(A - B*K);                % Riccati recursion
        S.rho(i,N) = max(abs(eig(A - B*K)));
    end
    k = find(S.rho(i,:) < 1, 1);
    if ~isempty(k), S.Nmin(i) = k; end
end

if nargin >= 4 && ~isempty(fileOut)
    f = figure('Color','w','Units','centimeters','Position',[2 2 16 8]);
    hold on; grid on; box on;
    for i = 1:numel(Pscales)
        if Pscales(i) == 0, nm = 'no terminal cost';
        else, nm = sprintf('P = %g x P_{LQR}', Pscales(i)); end
        plot(S.N, S.rho(i,:), 'LineWidth', 1.4, 'DisplayName', nm);
    end
    yline(1, 'k--', 'stability limit', 'HandleVisibility', 'off');
    for N = p.N_list, xline(N, ':', sprintf('N=%d', N), 'HandleVisibility', 'off'); end
    if ~isnan(S.Nmin(1)) && Pscales(1) == 0
        xline(S.Nmin(1), 'r-', sprintf('N_{min} = %d (%.0f ms)', S.Nmin(1), 1e3*S.Nmin(1)*p.ts), ...
              'HandleVisibility', 'off', 'LabelVerticalAlignment', 'bottom');
    end
    xlabel('Prediction horizon N (samples of 2 ms)');
    ylabel('max |eig(A_d - B_d K_N)|');
    title('Largest closed-loop eigenvalue magnitude (unconstrained MPC)');
    legend('Location', 'northeast');
    ylim([min(S.rho(:))-0.005, max(1.03, min(1.06, max(S.rho(:))))]);
    exportgraphics(f, fileOut, 'Resolution', 300);
end
end
