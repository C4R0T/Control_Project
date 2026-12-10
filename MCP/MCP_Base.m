clear; close all; clc;
%% --- Parameters ---

% --- Numeric Values ---
% Simulation
ts = 0.002; % Sampling time (s) 
% Motor
Rm = 7.5;       % Motor armature resistance (Ω)
kt = 0.042;     % Motor torque constant (N*m/A)
km = 0.042;     % Motor back-EMF constant (V*s/rad)
% im = motor current (Amp)
% Rotary arm
mr = 0.095;     % Rotary-arm mass (kg)
r = 0.085;      % Rotary-arm length (m)
Jr = mr*r^2/3;  % Rotary-arm inertia (kg*m2)
br = 1e-3;     % Rotary-arm viscous damping N*m*s/rad
% Pendulum link
mp = 0.024;     % Pendulum mass (kg)
Lp = 0.129;     % Pendulum length (m)
l = Lp/2;       % Pendulum centre-of-mass offset (m)
Jp = mp*Lp^2/3;  % Pendulum inertia (kg*m2)
bp = 5e-5; % Pendulum viscous damping (N*m*s/rad)
g = 9.81;       % Gravitational acceleration (m/s^2)

% --- Input and state derivatives ---
vm = 0;
x = zeros(4, 1);
x_dot = zeros(4, 1);
y = zeros(2, 1);

% --- Constraints ---
% Input constraints
u_max = inf;    % Default unconstrained
u_min = 0;
u_delta_max = inf;
u_delta_min = 0;
% State constraints
theta_max = inf;
alpha_max = 10 * 180/pi;
theta_min = 0;
alpha_min = 0;
theta_delta_max = inf;
alpha_delta_max = inf;
theta_delta_min = 0;
alpha_delta_min = 0;


%% --- Continuous Time Matrices ---

% --- Derivation ---
% im = (vm - km*theta_dot(1))/Rm
% tau = kt*im
% (Jr + mp*r^2)*theta_dot(2) - mp*l*r*alpha_dot(2) + br*theta_dot(1) = tau
% mp*l*r*theta_dot(2) - Jp*alpha_dot(2) + mp*g*l*alpha(1) - bp*alpha_dot(1) = 0
%
% (Jr + mp*r^2)*theta_dot(2) - mp*l*r*alpha_dot(2) = tau - br*theta_dot(1)
% mp*l*r*theta_dot(2) - Jp*alpha_dot(2) = -mp*g*l*alpha(1) + bp*alpha_dot(1)
%
% [Jr + mp*r^2 , -mp*l*r][theta_dot(2)]   [       tau - br*theta_dot(1)      ]
% [   mp*l*r   ,   -Jp  ][alpha_dot(2)] = [-mp*g*l*alpha(1) + bp*alpha_dot(1)]
%
% M^-1 = 1/det(M) * [d, -b; -c, a]
% Det = -(Jr + mp*r^2)*Jp + (mp*l*r)^2
%
% [theta_dot(2)]           [-Jp     ,   mp*l*r      ]   [       tau - br*theta_dot(1)      ]
% [alpha_dot(2)] = 1/Det * [-mp*l*r ,  (Jr + mp*r^2)] * [-mp*g*l*alpha(1) + bp*alpha_dot(1)]
%
% [theta_dot(2)]           [-Jp*(tau - br*theta_dot(1)) - mp^2*l^2*r*g*alpha(1) + mp*l*r*bp*alpha_dot(1)]
% [alpha_dot(2)] = 1/Det * [-mp*l*r*(tau - br*theta_dot(1)) + (Jr + mp*r^2)*(-mp*g*l*alpha(1) + bp*alpha_dot(1))]
%
% tau = kt*(u - km*theta(2))/Rm
%
% theta_dot(2)*Det = (-Jp*kt/Rm)*u + (Jp*(kt*km/Rm + br))*theta(2) + (-mp^2*l^2*r*g)*alpha(1) + (mp*l*r*bp)*alpha(2)
% alpha_dot(2)*Det = (-mp*l*r*kt/Rm)*u + (mp*l*r*(kt*km/Rm + br))*theta(2) + ((Jr + mp*r^2)*mp*g*l)*alpha(1) + ((Jr + mp*r^2)*bp)*alpha(2)
%
% [theta_dot(1)]          [0, 0, D, 0                                                       ] [theta(1)]   [0            ]
% [alpha_dot(1)]          [0, 0, 0, D                                                       ] [alpha(1)]   [0            ]
% [theta_dot(2)]          [0, -mp^2*l^2*r*g, Jp*(kt*km/Rm + br), mp*l*r*bp                  ] [theta(2)]   [-Jp*kt/Rm    ]
% [alpha_dot(2)] * Det  = [0, (Jr + mp*r^2)*mp*g*l, mp*l*r*(kt*km/Rm + br), (Jr + mp*r^2)*bp] [alpha(2)] + [-mp*l*r*kt/Rm] u
%
% x = [theta(1); alpha(1); theta(2); alpha(2)]
% x_dot = A*x + B*u

Det = -(Jr + mp*r^2)*(Jp) + (mp*l*r)^2;

A_c = [0, 0, Det, 0;
       0, 0, 0, Det;
       0, -mp^2*l^2*r*g, Jp*(kt*km/Rm + br), mp*l*r*bp;
       0, -(Jr + mp*r^2)*mp*g*l, mp*l*r*(kt*km/Rm + br), (Jr + mp*r^2)*bp] / Det;
    
B_c = [0; 0; -Jp*kt/Rm; -mp*l*r*kt/Rm] / Det;

C_c = [1, 0, 0, 0;
     0, 1, 0, 0];

D_c = zeros(2, 1);

%% --- Discrete-Time State-Space Model ---

% ---Derivation---
% x_dot(t) = A*x(t) + B*u(t)
% 
% x(t+1) = x(t) + x_dot(t)*ts
% 
% x(t+1) = x(t) + (A*x(t) + B*u(t))*ts
% 
% x(t+1) = I*x(t) + (A*x(t) + B*u(t))*ts
% 
% x(t+1) = I*x(t) + ts*A*x(t) + ts*B*u(t)
% 
% x(t+1) = (I + ts*A)*x(t) + (ts*B)*u(t)

A_d = (eye(4) + ts*A_c);

B_d = ts*B_c;

C_d = C_c;

D_d = D_c;

A = A_d; B = B_d; C = C_d; D = D_d;

% check_pendulum_model(A_c, B_c)

%% --- Save to a .mat file ---

save('pendulum_model.mat', ...
     'Ac', 'Bc', 'Cc', 'Dc', ...
     'Ad', 'Bd', 'Cd', 'Dd', 'ts');

function check_pendulum_model(A_c, B_c)
    %CHECK_PENDULUM_MODEL  Verify A_c,B_c against the Appendix A ODEs.
    %   Pass your matrices in; every test prints PASS or FAIL.
    
    % ---- parameters (Appendix A) ----------------------------------------
    mr = 0.095; r = 0.085; mp = 0.024; Lp = 0.129; g = 9.81;
    Rm = 7.5; kt = 0.042; km = 0.042; br = 1e-3; bp = 5e-5;
    Jr = mr*r^2/3;  Jp = mp*Lp^2/3;  l = Lp/2;
    ts = 0.002;
    
    % ---- TEST 1: ODE residual on random states --------------------------
    % x = [theta; alpha; theta_dot; alpha_dot],  u = vm
    rng(0);  worst = 0;
    for k = 1:5000
        x = [2*pi*(rand-0.5); 0.3*(rand-0.5); 5*(rand-0.5); 5*(rand-0.5)];
        u = 20*(rand-0.5);
    
        xdot = A_c*x + B_c*u;                 % model prediction
        tau  = kt*(u - km*x(3))/Rm;           % motor relation
    
        res1 = (Jr+mp*r^2)*xdot(3) - mp*l*r*xdot(4) + br*x(3) - tau;
        res2 = mp*l*r*xdot(3) - Jp*xdot(4) + mp*g*l*x(2) - bp*x(4);
        worst = max(worst, max(abs([res1 res2])));
    end
    fprintf('TEST 1  max |ODE residual| = %.3e  ', worst);
    if worst < 1e-10, disp('PASS'); else, disp('FAIL'); end
    
    % ---- TEST 2: pole pattern -------------------------------------------
    ev = eig(A_c);
    fprintf('TEST 2  poles: %s\n', mat2str(ev.', 4));
    nPos = sum(real(ev) > 1e-8);
    if nPos == 1 && all(abs(imag(ev)) < 1e-8)
        disp('        PASS  (one real unstable pole, rest real and stable)');
    else
        disp('        FAIL  (expect exactly one real positive pole, no complex pair)');
    end
    
    % ---- TEST 3: forward-Euler diagonals must be < 1 --------------------
    Ad = eye(4) + ts*A_c;
    fprintf('TEST 3  diag(Ad) = %s  ', mat2str(diag(Ad).', 6));
    if all(diag(Ad) < 1), disp('PASS'); else, disp('FAIL'); end
    
    % ---- TEST 4: the brief's check values -------------------------------
    fprintf('TEST 4  Ad(3,2) = %.4f (want 0.1103), Bd(3,1) = %.4f (want 0.0412)  ', ...
            Ad(3,2), ts*B_c(3));
    if abs(Ad(3,2)-0.1103) < 5e-5 && abs(ts*B_c(3)-0.0412) < 5e-5
        disp('PASS');
    else
        disp('FAIL');
    end
    
    % ---- TEST 5: symbolic cross-check -----------------------------------
    % Derive A_c from the ODEs independently and compare numerically.
    syms th al dth dal u real
    syms Jr_s Jp_s mp_s l_s r_s br_s bp_s g_s Rm_s kt_s km_s real
    tau_s = kt_s*(u - km_s*dth)/Rm_s;
    eq1 = (Jr_s+mp_s*r_s^2)*0 - mp_s*l_s*r_s*0 + br_s*dth - tau_s;   % placeholder
    % Build the mass matrix and invert it symbolically:
    M   = [Jr_s+mp_s*r_s^2, -mp_s*l_s*r_s;  mp_s*l_s*r_s, -Jp_s];
    rhs = [tau_s - br_s*dth; -mp_s*g_s*l_s*al + bp_s*dal];
    acc = simplify(M \ rhs);                       % [theta_ddot; alpha_ddot]
    Asym = [0 0 1 0; 0 0 0 1;
            jacobian(acc(1), [th al dth dal]);
            jacobian(acc(2), [th al dth dal])];
    Bsym = [0; 0; diff(acc(1),u); diff(acc(2),u)];
    vals = [Jr Jp mp l r br bp g Rm kt km];
    names = {'Jr_s','Jp_s','mp_s','l_s','r_s','br_s','bp_s','g_s','Rm_s','kt_s','km_s'};
    A_num = double(subs(Asym, sym(names), vals));
    B_num = double(subs(Bsym, sym(names), vals));
    err = max(abs([A_num(:)-A_c(:); B_num(:)-B_c(:)]));
    fprintf('TEST 5  symbolic vs numeric max error = %.3e  ', err);
    if err < 1e-9, disp('PASS'); else, disp('FAIL'); end
end
