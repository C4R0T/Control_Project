function s25_report_figure()
%S25_REPORT_FIGURE Compare the seven archived QLabs runs on common scales.
% Each trace uses every recorded sample. The final row expands the failed run.
root = fileparts(mfilename('fullpath'));
out = fullfile(root,'results','2_5');
T = readtable(fullfile(out,'table_2_5_all_runs.csv'),'TextType','string');
ids = ["B0","M3","M2","R15","R1","C31","R05"];
names = {'Arm  \theta (deg)','Pendulum  \alpha (deg)','Voltage  u (V)', ...
    'Change  \Delta u (V/sample)'};
yrange = {[-10 40],[-12 12],[-6 6],[-5.5 5.5]};
marks = {[0 15 30],[-10 0 10],[-5 0 5],[-5 0 5]};
ink = [0.08 0.18 0.27]; blue = [0.03 0.34 0.55]; red = [0.82 0.26 0.08];
fig = figure('Visible','off','Color','white','Units','centimeters', ...
    'Position',[1 1 22 23]);
cleanup = onCleanup(@()close(fig));
for i = 1:numel(ids)
    row = T(startsWith(T.runID,ids(i)+"_"),:);
    assert(height(row)==1,'Expected a unique record for %s.',ids(i));
    file = row.runID+".mat";
    if ids(i)=="B0", file="B0_baseline_N50_P1.mat"; end
    S = load(fullfile(root,'data',file),'lg');
    L = S.lg;
    t = L.t(:); u = L.u(:);
    signals = {rad2deg(L.x(:,1)),rad2deg(L.x(:,2)),u,[u(1);diff(u)]};
    bounds = [NaN,10,row.umax_V,row.dumax_V_per_sample];
    for j = 1:4
        pos = [0.105+(j-1)*0.228, 0.838-(i-1)*0.129-0.018*(i==7), 0.185, 0.104];
        ax = axes(fig,'Position',pos,'FontName','Arial','FontSize',10,...
            'XColor',ink,'YColor',ink,'TickDir','out','Box','off');
        hold(ax,'on');
        finiteTrace = signals{j}(isfinite(signals{j}));
        assert(all(finiteTrace >= yrange{j}(1) & finiteTrace <= yrange{j}(2)), ...
            'Check plot limits for %s, column %d.',ids(i),j);
        ylim(ax,yrange{j}); yticks(ax,marks{j});
        if ids(i)=="R05"
            xlim(ax,[0 0.24]); xticks(ax,[0 0.1 0.2]);
            xlabel(ax,'Time (s)','FontSize',10);
        else
            xlim(ax,[0 10]); xticks(ax,[0 3 7 10]);
            if i<6, xticklabels(ax,{}); end
        end
        grid(ax,'on'); ax.GridAlpha=0.15;
        plot(ax,t,signals{j},'Color',blue,'LineWidth',0.6);
        if j==1
            stairs(ax,t,rad2deg(L.r(:)),'--','Color',ink,'LineWidth',1.05);
            text(ax,-0.29,0.5,ids(i),'Units','normalized','HorizontalAlignment','right',...
                'FontSize',11,'FontWeight','bold','Color',ink);
        elseif bounds(j)<=yrange{j}(2)
            yline(ax,[-1 1]*bounds(j),'--','Color',red,'LineWidth',0.9);
        end
        if j==2 && L.failed
            plot(ax,t(end),signals{2}(end),'o','Color',red,'MarkerFaceColor',red,'MarkerSize',4);
        end
        if i==1, title(ax,names{j},'FontSize',10.5,'Color',ink); end
    end
end
exportgraphics(fig,fullfile(out,'fig_2_5_traces.png'),'Resolution',300);
end
