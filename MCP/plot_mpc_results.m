%% PLOT CONSTRAINED MPC RESULTS

figure('Color','w');

tiledlayout(4,1);


%% 1. Rotary arm angle

nexttile;

t = out.tout;

plot(t, ...
     rad2deg(out.theta.signals.values), ...
     'LineWidth',1.2);

yline(0,'k--');

ylabel('\theta [deg]');
title('Rotary arm angle');

grid on;


%% 2. Pendulum angle

nexttile;

plot(t, ...
     rad2deg(out.alpha.signals.values), ...
     'LineWidth',1.2);

yline(0,'k--');

yline(0.6,'r--');
yline(-0.6,'r--');

ylabel('\alpha [deg]');
title('Pendulum angle');

grid on;


%% 3. Applied motor voltage

nexttile;

plot(t, ...
     out.U.signals.values, ...
     'LineWidth',1.2);

yline(umax,'r--');
yline(umin,'r--');

ylabel('u [V]');
title('Applied motor voltage');

grid on;


%% 4. Change in applied voltage

nexttile;

plot(t, ...
     out.dU.signals.values, ...
     'LineWidth',1.2);

yline(dumax,'r--');
yline(dumin,'r--');

ylabel('\Delta u [V/sample]');
xlabel('Time [s]');

title('Input variation');

grid on;


%% Overall figure title

sgtitle(sprintf( ...
    'Constrained MPC: N = %d, Umax = %.2f V, DUmax = %.2f V', ...
    N, umax, dumax));


%% Calculate performance metrics
% Consider the samples for which MPC was active.
% Ideally restrict these further to your chosen test interval.

active = out.status.signals.values(:) == 0;
t_active = t(active);

u = out.U.signals.values(:);
du = out.dU.signals.values(:);

active_u = ismembertol(t, t_active, 1e-8);
active_du = ismembertol(t, t_active, 1e-8);

u = u(active_u);
du = du(active_du);

tol = 1e-5;

RMS_u = sqrt(mean(u.^2));
RMS_du = sqrt(mean(du.^2));

% Number of samples where the constraints are active
input_activations = sum(abs(abs(u)-umax) <= tol);
rate_activations = sum(abs(abs(du)-dumax) <= tol);

% Number of samples where the constraints are violated
input_violations = sum(abs(u) > umax + tol);
rate_violations = sum(abs(du) > dumax + tol);

% Solver failures (exclude disabled controller)
status = out.status.signals.values(:);
solver_failures = sum(status ~= 0 & status ~= -1);


%% Display performance metrics

fprintf('\nMPC Performance Metrics\n');
fprintf('------------------------\n');

fprintf('RMS voltage: %.4f V\n', RMS_u);
fprintf('RMS voltage change: %.4f V/sample\n', RMS_du);

fprintf('Voltage constraint activations: %d\n', ...
    input_activations);

fprintf('Rate constraint activations: %d\n', ...
    rate_activations);

fprintf('Voltage constraint violations: %d\n', ...
    input_violations);

fprintf('Rate constraint violations: %d\n', ...
    rate_violations);

fprintf('Solver failures: %d\n', solver_failures);