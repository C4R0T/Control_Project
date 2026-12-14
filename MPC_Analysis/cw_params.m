function p = cw_params()
%CW_PARAMS  All settings for Sections 2.3 (horizon N) and 2.4 (terminal weight P).
%   State  x = [theta; alpha; theta_dot; alpha_dot]   (rad, rad/s)
%   Input  u = motor voltage (V)

%% Teams model (MCP/pendulum_model.mat, forward Euler)
p.ts = 0.002;                                  % sampling time (s)
here = fileparts(mfilename('fullpath'));
S = load(fullfile(fileparts(here), 'MCP', 'pendulum_model.mat'), 'A', 'B', 'ts');
assert(abs(S.ts - p.ts) < eps, 'Team model uses a different ts.');
p.Ad = S.A;
p.Bd = S.B;
p.Ac = (p.Ad - eye(4))/p.ts;                   % continuous model behind the Euler step
p.Bc = p.Bd/p.ts;
p.Cr = [1 0 0 0];                              % tracked output: arm angle theta

if abs(p.Ad(3,2) - 0.1103) > 5e-4 || abs(p.Bd(3,1) - 0.0412) > 5e-4
    warning('Ad(3,2) = %.4f, Bd(3,1) = %.4f do not match the brief (0.1103, 0.0412).', ...
            p.Ad(3,2), p.Bd(3,1));
end

%% Teams weights and limits (fixed so only N or P changes)
p.Q = diag([10, 100, 1, 1]);                   % theta, alpha, theta_dot, alpha_dot
p.R = 1;
p.umax  = 5;                                   % |u(t)|          <= umax  (V)
p.dumax = 10;                                  % |u(t) - u(t-1)| <= dumax (V per sample)
p.solver = 'quadprog';

%% What is varied
p.N_list     = [10 30 50 80 150 300];          % Section 2.3 (P = P_LQR)
p.N_list_24  = [50 300];                       % Section 2.4
p.Pscale_24  = [0 1];                          % P = 0 or P_LQR

%% Test: MPC engages when |alpha| <= 10 deg, then holds, steps the arm and returns
p.Tsim          = 10;                          % run length after engaging (s)
p.ref.amp_deg   = 30;                          % arm step (deg)
p.ref.t_on      = 3;                           % step up (s)
p.ref.t_off     = 7;                           % step back (s)
p.alphaFail_deg = 10;                          % leaving this band = lost balance

%% Metrics
p.metrics.band_frac     = 0.05;                % settling band: 5% of the step
p.metrics.alphaBand_deg = 0.5;                 % alpha settled when |alpha| < 0.5 deg
p.metrics.ssWindow      = 0.5;                 % last 0.5 s of a phase = steady state
p.metrics.smooth_n      = 39;                  % one 13 Hz limit-cycle period (78 ms)

%% Plot axes (same for every figure)
p.plotLim.theta = [-25 40];                    % deg
p.plotLim.alpha = [-12 12];                    % deg
p.plotLim.du    = [-5 5];                      % V/sample

%% Folders
p.dataDir    = fullfile(here, 'data');
p.resultsDir = fullfile(here, 'results');
end
