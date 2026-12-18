function uout = MPC_Pendulum(x, t)
%MPC_PENDULUM MPC controller called by Pendulum_MPC_QLabs.slx.
% mpcCfg fields: N, Pscale, model, optional umax, dumax, Bscale, delay.
persistent ctrl p lastT L k t0 uprev failed wall0 cfg dly uhist
isPre = ischar(x) && strcmpi(x,'prebuild');
if ischar(x) && ~isPre
    if isempty(L), uout = struct(); return; end
    uout = structfun(@(v) v(1:k,:),L,'UniformOutput',false);
    uout.t0=t0; uout.failed=failed; return
end
if isPre || isempty(ctrl) || t < lastT
    p = cw_params(); cfg = evalin('base','mpcCfg');
    if isfield(cfg,'umax'), p.umax=cfg.umax; end
    if isfield(cfg,'dumax'), p.dumax=cfg.dumax; end
    validateattributes(p.umax,{'numeric'},{'scalar','real','finite','positive'});
    validateattributes(p.dumax,{'numeric'},{'scalar','real','finite','positive'});
    if isfield(cfg,'Bscale'), p.Bd=cfg.Bscale*p.Bd; end
    dly=0; if isfield(cfg,'delay'), dly=cfg.delay; end
    uhist=zeros(dly,1);
    ctrl=cw_build_mpc(p,cfg.N,cfg.Pscale);
    n=ceil(600/p.ts);
    L=struct('t',nan(n,1),'x',nan(n,4),'u',nan(n,1),'r',nan(n,1), ...
        'enabled',false(n,1),'solveTime',nan(n,1),'flag',zeros(n,1),'wall',nan(n,1));
    k=0; t0=NaN; uprev=0; failed=false; wall0=tic;
    fprintf('MPC_Pendulum: N=%d, Pscale=%g, umax=%g V, dumax=%g V/sample\n', ...
        cfg.N,cfg.Pscale,p.umax,p.dumax);
    if isPre, lastT=-Inf; uout=[]; return; end
end
lastT=t; x=x(:);
enabled=abs(x(2))<=deg2rad(p.alphaFail_deg);
if enabled && isnan(t0), t0=t; end
if ~enabled && ~isnan(t0), failed=true; end
if isnan(t0), r=0; else, r=cw_reference(p,t-t0); end
if enabled
    tic; xc=x;
    for j=1:dly, xc=p.Ad*xc+p.Bd*uhist(j); end
    [uout,flag]=ctrl({xc,r,uprev}); st=toc;
    if flag~=0 || any(isnan(uout)), uout=uprev; end
else
    uout=0; flag=0; st=NaN;
end
k=k+1;
if k<=numel(L.t)
    L.t(k)=t; L.x(k,:)=x'; L.u(k)=uout; L.r(k)=r;
    L.enabled(k)=enabled; L.solveTime(k)=st; L.flag(k)=flag; L.wall(k)=toc(wall0);
end
uprev=uout;
if dly>0, uhist=[uhist(2:end);uprev]; end
if isfield(cfg,'model') && ~isnan(t0) && (t-t0>=p.Tsim+0.1 || failed)
    set_param(cfg.model,'SimulationCommand','stop');
end
end
