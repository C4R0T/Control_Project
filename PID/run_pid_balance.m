clear; clc; close all;
p = qube_params();  ts = p.ts;  q = 2*pi/2048;  N = round(30/ts);  h = ts/10;
[A, B, C, D, Ad, Bd] = qube_linear_model(p)
poles_discrete = eig(Ad).'
x = [0; deg2rad(5); 0; 0];  integral = [0; 0];  derivative = [0; 0];  y = zeros(N, 4);
[~, ~, e] = qlabs_pid_block(round(x(1)/q)*q, round((x(2) + pi)/q)*q, [0; 0], integral, derivative);
for k = 1:N
    theta = round(x(1)/q)*q;  alpha = round((x(2) + pi)/q)*q;
    [u, integral, e, derivative, alpha_up] = qlabs_pid_block(theta, alpha, e, integral, derivative);
    u = min(max(u, -10), 10);
    y(k, :) = [(k - 1)*ts, theta, alpha_up, u];
    for j = 1:10
        k1 = qube_nonlinear_dynamics(x, u, p);           k2 = qube_nonlinear_dynamics(x + h/2*k1, u, p);
        k3 = qube_nonlinear_dynamics(x + h/2*k2, u, p);  k4 = qube_nonlinear_dynamics(x + h*k3, u, p);
        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    if k == round(15/ts), x(4) = x(4) + 0.3; end
    if abs(x(2)) > pi/2, error('Pendulum fell at t = %.2f s', y(k, 1)); end
end
plot_pid_evidence(y(:, 1), y(:, 2), y(:, 3), y(:, 4), [20 30]);
