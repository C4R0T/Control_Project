clear; clc; close all;

p = qube_params();
ts = p.ts;

[A, B, C, D, Ad, Bd] = qube_linear_model(p);
disp('Continuous-time A ='); disp(A);
disp('Continuous-time B ='); disp(B);
disp('Open-loop poles (continuous):'); disp(eig(A).');
disp('Discrete-time Ad (ts = 2 ms) ='); disp(Ad);
disp('Discrete-time Bd ='); disp(Bd);
disp('Open-loop poles (discrete, |z|>1 is unstable):'); disp(eig(Ad).');


g_alpha = struct('Kp', 35, 'Ki', 5, 'Kd', 3.0, 'Tf', 0.01, 'umax', p.Vmax);

g_theta = struct('Kp', -2.5, 'Ki', 0, 'Kd', -1.8, 'Tf', 0.01, 'umax', p.Vmax);

T        = 30;                 
alpha0   = deg2rad(5);         
t_tap    = 15;                
tap      = 0.3;                
ss_win   = [20 T];   
spec_deg = 0.6;               

N     = round(T/ts);
x     = [0; alpha0; 0; 0];
q     = 2*pi/p.enc_counts;     
nsub  = 10;  h = ts/nsub;      

st_a = pid_init();  st_t = pid_init();
t = (0:N-1)'*ts;  th_log = zeros(N,1);  al_log = zeros(N,1);  u_log = zeros(N,1);

for k = 1:N
    
    theta_m = round(x(1)/q)*q;
    alpha_m = round(x(2)/q)*q;

    [u_a, st_a] = pid_step(0 - alpha_m, st_a, g_alpha, ts);
    [u_t, st_t] = pid_step(0 - theta_m, st_t, g_theta, ts);
    u = min(max(u_a + u_t, -p.Vmax), p.Vmax);

    th_log(k) = x(1);  al_log(k) = x(2);  u_log(k) = u;

    for j = 1:nsub
        k1 = qube_nonlinear_dynamics(x,          u, p);
        k2 = qube_nonlinear_dynamics(x + h/2*k1, u, p);
        k3 = qube_nonlinear_dynamics(x + h/2*k2, u, p);
        k4 = qube_nonlinear_dynamics(x + h*k3,   u, p);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    if abs(t(k) - t_tap) < ts/2, x(4) = x(4) + tap; end
    if abs(x(2)) > pi/2, error('Pendulum fell at t = %.2f s', t(k)); end
end

th_deg = rad2deg(th_log);  al_deg = rad2deg(al_log);
w = t >= ss_win(1) & t <= ss_win(2);
ss_max  = max(abs(al_deg(w)));
ss_mean = mean(al_deg(w));
ss_rms  = sqrt(mean(al_deg(w).^2));
fprintf('\nSteady-state window %g-%g s:\n', ss_win);
fprintf('  max |alpha| = %.3f deg, mean = %.3f deg, RMS = %.3f deg\n', ss_max, ss_mean, ss_rms);
if ss_max <= spec_deg, verdict = 'PASS'; else, verdict = 'FAIL'; end
fprintf('  spec |alpha| <= %.1f deg: %s\n', spec_deg, verdict);
fprintf('  balanced for the full %g s, max |u| = %.2f V\n', T, max(abs(u_log)));

fig = figure('Name', 'PID balance', 'Position', [100 100 900 900]);

subplot(4,1,1);
plot(t, th_deg, 'LineWidth', 1.2); hold on; grid on;
ylabel('\theta (deg)'); title('Rotary arm angle \theta(t)');
plot([t_tap t_tap], ylim, 'k:'); 

subplot(4,1,2);
plot(t, al_deg, 'LineWidth', 1.2); hold on; grid on;
plot([t(1) t(end)],  spec_deg*[1 1], 'r--', [t(1) t(end)], -spec_deg*[1 1], 'r--');
ylabel('\alpha (deg)'); title('Pendulum angle \alpha(t) (0 = upright), red dashed = \pm0.6^\circ spec');
plot([t_tap t_tap], ylim, 'k:');  

subplot(4,1,3);
plot(t(w), al_deg(w), 'LineWidth', 1.2); hold on; grid on;
plot(ss_win,  spec_deg*[1 1], 'r--', ss_win, -spec_deg*[1 1], 'r--');
ylim([-1 1]); ylabel('\alpha (deg)');
title(sprintf('Steady-state \\alpha, %g-%g s: max |\\alpha| = %.2f^\\circ (spec \\pm0.6^\\circ)', ss_win, ss_max));

subplot(4,1,4);
plot(t, u_log, 'LineWidth', 1.0); grid on;
ylabel('V_m (V)'); xlabel('Time (s)'); title('Motor voltage u(t)');

saveas(fig, 'pid_balance_plots.png');
