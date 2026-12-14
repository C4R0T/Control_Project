function [ctrl, info] = cw_build_mpc(p, N, Pscale)
%CW_BUILD_MPC  YALMIP MPC with horizon N, terminal weight Pscale*P_LQR,
%   |u| and |du| limits and a steady-state target for the arm reference.
%   ctrl({x, r, uprev}) returns the first input u_0.

A = p.Ad;  B = p.Bd;  Q = p.Q;  R = p.R;
nx = size(A,1);  nu = size(B,2);

% Terminal weight
if Pscale > 0
    [~, Plqr] = dlqr(A, B, Q, R);              % discrete Riccati solution
    P = Pscale*Plqr;
else
    P = zeros(nx);
end

% Steady-state target for reference r:  (A - I) xss + B uss = 0,  Cr xss = r
Mss = [A - eye(nx), B; p.Cr, zeros(size(p.Cr,1), nu)] \ [zeros(nx,1); 1];

tBuild = tic;
yalmip('clear');
x     = sdpvar(nx, N+1, 'full');               % predicted states x_0 ... x_N
u     = sdpvar(nu, N,   'full');               % predicted inputs u_0 ... u_{N-1}
x0    = sdpvar(nx, 1);                         % measured state
r     = sdpvar(1, 1);                          % arm-angle reference
uprev = sdpvar(nu, 1);                         % last applied input
xss = Mss(1:nx)*r;
uss = Mss(nx+1:end)*r;

objective   = 0;
constraints = [x(:,1) == x0];
for k = 1:N
    e  = x(:,k) - xss;
    eu = u(:,k) - uss;
    objective = objective + e'*Q*e + eu'*R*eu;                       % stage cost
    constraints = [constraints, x(:,k+1) == A*x(:,k) + B*u(:,k)];     % model
    constraints = [constraints, -p.umax <= u(:,k) <= p.umax];         % |u|
    if k == 1, du = u(:,1) - uprev; else, du = u(:,k) - u(:,k-1); end
    constraints = [constraints, -p.dumax <= du <= p.dumax];           % |du|
end
eN = x(:,N+1) - xss;
objective = objective + eN'*P*eN;                                    % terminal cost

ops  = sdpsettings('solver', p.solver, 'verbose', 0);
ctrl = optimizer(constraints, objective, ops, {x0, r, uprev}, u(:,1));

info.N          = N;
info.Pscale     = Pscale;
info.P          = P;
info.buildTime  = toc(tBuild);
info.horizonSec = N*p.ts;
end
