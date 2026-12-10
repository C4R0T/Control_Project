function [u, integral, e, derivative, alpha_up] = qlabs_pid_block(theta, alpha, pre_e, pre_integral, pre_derivative)
Kp = [35 -2.5];  Ki = [5 0];  Kd = [3 -1.8];  Tf = 0.01;  ts = 0.002;
alpha_up = mod(alpha, 2*pi) - pi;
e = [0 - alpha_up; 0 - theta];
integral = pre_integral + e*ts;
derivative = (Tf*pre_derivative + e - pre_e)/(Tf + ts);
u = Kp*e + Ki*integral + Kd*derivative;
if abs(u) > 10, integral = pre_integral; end
if abs(alpha_up) > 20*pi/180, u = 0; integral = [0; 0]; end
end
