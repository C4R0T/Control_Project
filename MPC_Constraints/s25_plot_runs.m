function fig = s25_plot_runs(logs, infos, labels, outFile, titleText)
%S25_PLOT_RUNS Four-panel time-domain evidence for theta, alpha, u and du.
fig=figure('Color','w','Units','centimeters','Position',[2 2 19 12]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
ax=gobjects(4,1); for k=1:4, ax(k)=nexttile; hold(ax(k),'on'); grid(ax(k),'on'); box(ax(k),'on'); end
C=lines(numel(logs));
for j=1:numel(logs)
    L=logs{j}; I=infos{j}; du=[L.u(1);diff(L.u(:))];
    plot(ax(1),L.t,rad2deg(L.x(:,1)),'Color',C(j,:),'LineWidth',1.1,'DisplayName',labels{j});
    plot(ax(2),L.t,rad2deg(L.x(:,2)),'Color',C(j,:),'LineWidth',1.1,'DisplayName',labels{j});
    plot(ax(3),L.t,L.u,'Color',C(j,:),'LineWidth',1.0,'DisplayName',labels{j});
    plot(ax(4),L.t,du,'Color',C(j,:),'LineWidth',1.0,'DisplayName',labels{j});
    yline(ax(3),I.umax,'--','Color',C(j,:),'HandleVisibility','off'); yline(ax(3),-I.umax,'--','Color',C(j,:),'HandleVisibility','off');
    yline(ax(4),I.dumax,':','Color',C(j,:),'HandleVisibility','off'); yline(ax(4),-I.dumax,':','Color',C(j,:),'HandleVisibility','off');
end
[~,jref]=max(cellfun(@(L)L.t(end),logs));
plot(ax(1),logs{jref}.t,rad2deg(logs{jref}.r),'k:','LineWidth',1.3,'DisplayName','reference');
yline(ax(2),10,'k:','HandleVisibility','off'); yline(ax(2),-10,'k:','HandleVisibility','off');
ylabel(ax(1),'\theta (deg)'); ylabel(ax(2),'\alpha (deg)'); ylabel(ax(3),'u (V)'); ylabel(ax(4),'\Delta u (V/sample)');
xlabel(ax(3),'Time (s)'); xlabel(ax(4),'Time (s)');
title(ax(1),titleText,'Interpreter','none');
legend(ax(1),'Location','southoutside','NumColumns',2);
linkaxes(ax,'x'); xlim(ax(1),[0 max(cellfun(@(L)L.t(end),logs))]);
if ~isempty(outFile), exportgraphics(fig,outFile,'Resolution',300); end
end
