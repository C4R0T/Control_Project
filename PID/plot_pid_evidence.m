function s = plot_pid_evidence(t, theta, alpha, u, win)
if nargin < 5, win = [t(end) - 10, t(end)]; end
t = t(:);  th = rad2deg(theta(:));  al = rad2deg(alpha(:));  w = t >= win(1) & t <= win(2);
s = [max(abs(al(w))), mean(al(w)), sqrt(mean(al(w).^2))];
r = {'FAIL', 'PASS'};  r = r{1 + (s(1) <= 0.6)};
figure('Position', [100 100 900 900]);
subplot(4, 1, 1); plot(t, th); grid on; xlabel('t (s)'); ylabel('\theta (deg)'); title('Rotary arm angle \theta(t)');
subplot(4, 1, 2); plot(t, al, t([1 end]), [0.6 0.6], 'r--', t([1 end]), [-0.6 -0.6], 'r--'); grid on;
xlabel('t (s)'); ylabel('\alpha (deg)'); title('Pendulum angle \alpha(t), 0 = upright, red = \pm0.6^\circ spec');
subplot(4, 1, 3); plot(t(w), al(w), win, [0.6 0.6], 'r--', win, [-0.6 -0.6], 'r--'); grid on; xlim(win); ylim([-1 1]*max(1, 1.2*s(1)));
xlabel('t (s)'); ylabel('\alpha (deg)');
title(sprintf('Steady state %g-%g s: max|\\alpha| = %.3f^\\circ, mean = %+.3f^\\circ, RMS = %.3f^\\circ: %s', win, s, r));
subplot(4, 1, 4); plot(t, u); grid on; xlabel('t (s)'); ylabel('V_m (V)'); title('Motor voltage u(t)');
saveas(gcf, 'pid_evidence.png');
fprintf('Steady state %g-%g s: max|alpha| = %.3f deg, mean = %+.3f deg, RMS = %.3f deg: %s\n', win, s, r);
end
