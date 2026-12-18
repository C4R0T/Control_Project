function m = s25_metrics(lg, info, p)
%S25_METRICS Quantitative metrics for one Section 2.5 run.
% du(k) is measured against the previously applied input; first previous input = 0.
t=lg.t(:); u=lg.u(:); x=lg.x;
if isempty(u) || size(x,1)~=numel(u), error('Malformed run log.'); end
du=[u(1);diff(u)];
valid=isfinite(u) & all(isfinite(x),2);
if ~any(valid), error('No valid samples in run.'); end
th=rad2deg(x(:,1)); al=rad2deg(x(:,2));
uv=u(valid); dv=du(valid); av=al(valid); tv=t(valid);
umax=info.umax; dumax=info.dumax; tol=1e-3;
m.runID=char(info.runID); m.study=studyName(m.runID);
m.umax_V=umax; m.dumax_V_per_sample=dumax;
m.N=info.N; m.Pscale=info.Pscale; m.Ts=info.Ts;
m.duration_s=t(find(valid,1,'last'))-t(find(valid,1,'first'));
m.stable=~logical(lg.failed); m.tFail_s=lg.tFail;
m.theta_peak_abs_deg=max(abs(th(valid)));
m.alpha_peak_abs_deg=max(abs(av)); m.alpha_rms_deg=sqrt(mean(av.^2));
m.u_peak_abs_V=max(abs(uv)); m.u_rms_V=sqrt(mean(uv.^2));
m.du_peak_abs_V_per_sample=max(abs(dv)); m.du_rms_V_per_sample=sqrt(mean(dv.^2));
m.u_total_variation_V=sum(abs(diff(uv)));
m.nU_active=sum(abs(uv)>=umax-tol);
m.pctU_active=100*m.nU_active/numel(uv);
m.nDu_active=sum(abs(dv)>=dumax-tol);
m.pctDu_active=100*m.nDu_active/numel(dv);
m.nU_violations=sum(abs(uv)>umax+tol);
m.nDu_violations=sum(abs(dv)>dumax+tol);
m.nSolverFail=sum(lg.flag(valid)~=0);
st=lg.solveTime(valid & isfinite(lg.solveTime))*1e3;
if isempty(st), m.solve_mean_ms=NaN; m.solve_p95_ms=NaN; m.solve_max_ms=NaN; m.solve_overrun_pct=NaN;
else, st=sort(st); m.solve_mean_ms=mean(st); m.solve_p95_ms=st(max(1,ceil(0.95*numel(st)))); m.solve_max_ms=max(st); m.solve_overrun_pct=100*mean(st>info.Ts*1e3); end
% Arm tracking metrics during the 30-degree step (3 s to 7 s).
idx=valid & t>=info.step_on_s & t<info.step_off_s;
if any(idx)
    ti=t(idx); yi=movmean(th(idx),max(3,round(0.078/info.Ts)));
    target=info.reference_deg; band=0.05*abs(target);
    outside=abs(yi-target)>band;
    last=find(outside,1,'last');
    if isempty(last), m.theta_settle_s=0; elseif last==numel(ti), m.theta_settle_s=NaN; else, m.theta_settle_s=ti(last+1)-info.step_on_s; end
    m.theta_overshoot_pct=max(0,(max(yi)-target)/abs(target)*100);
    nTail=min(numel(yi),max(1,round(0.5/info.Ts)));
    m.theta_step_final_error_deg=target-mean(yi(end-nTail+1:end));
else
    m.theta_settle_s=NaN; m.theta_overshoot_pct=NaN; m.theta_step_final_error_deg=NaN;
end
m.operationally_feasible=m.stable && m.nSolverFail==0 && m.nU_violations==0 && m.nDu_violations==0;
end
function s=studyName(id)
if startsWith(id,'B0'), s='baseline'; elseif startsWith(id,'M'), s='magnitude'; elseif startsWith(id,'R'), s='rate'; elseif startsWith(id,'C'), s='combined'; else, s='other'; end
end
