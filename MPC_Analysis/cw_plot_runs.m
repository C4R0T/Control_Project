function fig = cw_plot_runs(logs, labels, p, fileOut, tlim)
%CW_PLOT_RUNS  Overlay theta, alpha, u and du of several runs.
%   logs    - cell array of runs (t, x, u, r)
%   labels  - legend entries
%   fileOut - PNG to write ('' = do not save)
%   tlim    - [t0 t1] time window (default: whole run)

if nargin < 5 || isempty(tlim), tlim = [0 p.Tsim]; end
n   = numel(logs);
col = lines(max(n,1));
sty = {'-','--','-.',':'};

fig = figure('Color','w','Units','centimeters','Position',[2 2 17 10.5]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
ax = gobjects(4,1);
for i = 1:4, ax(i) = nexttile; hold on; grid on; box on; end

for j = 1:n
    L = logs{j};
    s = sty{mod(j-1,numel(sty))+1};
    du = [L.u(1); diff(L.u(:))];
    plot(ax(1), L.t, rad2deg(L.x(:,1)), s, 'Color', col(j,:), 'LineWidth', 1.2);
    plot(ax(2), L.t, rad2deg(L.x(:,2)), s, 'Color', col(j,:), 'LineWidth', 1.2);
    plot(ax(3), L.t, L.u,               s, 'Color', col(j,:), 'LineWidth', 1.0);
    plot(ax(4), L.t, du,                s, 'Color', col(j,:), 'LineWidth', 1.0);
end

% Reference (from the longest run, as another may have fallen) and limits
[~, jl] = max(cellfun(@(L) L.t(end), logs));
plot(ax(1), logs{jl}.t, rad2deg(logs{jl}.r), 'k:', 'LineWidth', 1.2);
yline(ax(3),  p.umax,  'r--');  yline(ax(3), -p.umax,  'r--');
yline(ax(4),  p.dumax, 'r--');  yline(ax(4), -p.dumax, 'r--');
yline(ax(2),  p.alphaFail_deg, 'k:');  yline(ax(2), -p.alphaFail_deg, 'k:');   % balance band

ylabel(ax(1), '\theta (deg)');
ylabel(ax(2), '\alpha (deg)');
ylabel(ax(3), 'u (V)');
ylabel(ax(4), '\Deltau (V/sample)');
xlabel(ax(3), 'Time (s)');  xlabel(ax(4), 'Time (s)');
ylim(ax(1), p.plotLim.theta);
ylim(ax(2), p.plotLim.alpha);
ylim(ax(3), 1.15*[-p.umax p.umax]);
ylim(ax(4), p.plotLim.du);
linkaxes(ax, 'x');  xlim(ax(1), tlim);

lgd = legend(ax(1), [labels(:)', {'reference'}]);
lgd.Layout.Tile = 'south';
lgd.NumColumns  = min(n+1, 4);
set(ax, 'FontSize', 10);

if ~isempty(fileOut)
    exportgraphics(fig, fileOut, 'Resolution', 300);
end
end
