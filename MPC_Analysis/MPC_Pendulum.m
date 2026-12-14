function uout = MPC_Pendulum(x, t)
%MPC_PENDULUM  MPC called every 2 ms by the MATLAB Function block of
%   qlabs/Pendulum_MPC_QLabs.slx as MPC_Pendulum(u(1:4), u(5)),
%   with x = [theta; alpha; theta_dot; alpha_dot] and t = simulation time.
%   N and Pscale come from mpcCfg in the base workspace (set by qlabs_run).
%   MPC_Pendulum('prebuild') builds the controller; MPC_Pendulum('log')
%   returns the log of the last run.

persistent ctrl p lastT L k t0 uprev failed wall0 cfg dly uhist

isPre = ischar(x) && strcmpi(x, 'prebuild');
if ischar(x) && ~isPre                         % log request
    if isempty(L), uout = struct(); return; end
    uout = structfun(@(v) v(1:k,:), L, 'UniformOutput', false);
    uout.t0 = t0;  uout.failed = failed;
    return
end

% ---- Build at the start of each run --------------------------------------
if isPre || isempty(ctrl) || t < lastT
    p = cw_params();
    cfg = evalin('base', 'mpcCfg');
    % Diagnostic only (off by default): scale the model's input gain and
    % predict the state over a known loop delay (QLabs fit: 2.5x, 3 samples)
    if isfield(cfg, 'Bscale'), p.Bd = cfg.Bscale*p.Bd; end
    dly = 0;  if isfield(cfg, 'delay'), dly = cfg.delay; end
    uhist = zeros(dly, 1);
    ctrl = cw_build_mpc(p, cfg.N, cfg.Pscale);
    n = ceil(600/p.ts);                        % room for 10 minutes
    L = struct('t', nan(n,1), 'x', nan(n,4), 'u', nan(n,1), 'r', nan(n,1), ...
               'enabled', false(n,1), 'solveTime', nan(n,1), 'flag', zeros(n,1), ...
               'wall', nan(n,1));
    k = 0;  t0 = NaN;  uprev = 0;  failed = false;  wall0 = tic;
    fprintf('MPC_Pendulum: built N = %d, Pscale = %g\n', cfg.N, cfg.Pscale);
    if isPre, lastT = -Inf; uout = []; return; end
end
lastT = t;
x = x(:);

% ---- Balance-enable rule of the Simulink model (|alpha| <= 10 deg) --------
enabled = abs(x(2)) <= deg2rad(p.alphaFail_deg);
if enabled && isnan(t0), t0 = t; end           % balance just engaged
if ~enabled && ~isnan(t0), failed = true; end  % fell after engaging
if isnan(t0), r = 0; else, r = cw_reference(p, t - t0); end

% ---- Solve (only while balance is on; otherwise the switch applies 0 V) ---
if enabled
    tic;
    xc = x;
    for j = 1:dly, xc = p.Ad*xc + p.Bd*uhist(j); end
    [uout, flag] = ctrl({xc, r, uprev});
    st = toc;
    if flag ~= 0 || any(isnan(uout)), uout = uprev; end   % hold on solver failure
else
    uout = 0;  flag = 0;  st = NaN;
end

% ---- Log ------------------------------------------------------------------
k = k + 1;
if k <= numel(L.t)
    L.t(k) = t;  L.x(k,:) = x';  L.u(k) = uout;  L.r(k) = r;
    L.enabled(k) = enabled;  L.solveTime(k) = st;  L.flag(k) = flag;
    L.wall(k) = toc(wall0);                    % wall-clock time (s)
end
uprev = uout;
if dly > 0, uhist = [uhist(2:end); uprev]; end

% ---- Stop the model once the test is over or the pendulum fell ------------
if isfield(cfg, 'model') && ~isnan(t0) && (t - t0 >= p.Tsim + 0.1 || failed)
    set_param(cfg.model, 'SimulationCommand', 'stop');
end
end
