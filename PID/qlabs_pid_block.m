function u = qlabs_pid_block(theta, alpha)

ALPHA_FROM_DOWN = true;
SIGN = 1;
ts   = 0.002;
Vmax = 10;

Kp_a = 35;   Ki_a = 5;  Kd_a = 3.0;
Kp_t = -2.5;            Kd_t = -1.8;
Tf   = 0.01;                          
a    = Tf/(Tf + ts);

persistent I_a e_a_prev D_a e_t_prev D_t active
if isempty(I_a)
    I_a = 0; e_a_prev = 0; D_a = 0; e_t_prev = 0; D_t = 0; active = false;
end

if ALPHA_FROM_DOWN
    alpha_up = mod(alpha, 2*pi) - pi;
else
    alpha_up = alpha;
end

if abs(alpha_up) > 20*pi/180
    active = false;  u = 0;  return;
end

e_a = 0 - alpha_up;
e_t = 0 - theta;
if ~active                       
    I_a = 0; D_a = 0; D_t = 0; e_a_prev = e_a; e_t_prev = e_t; active = true;
end

D_a = a*D_a + (1-a)*(e_a - e_a_prev)/ts;
D_t = a*D_t + (1-a)*(e_t - e_t_prev)/ts;

I_new = I_a + ts*e_a;
u_raw = SIGN*(Kp_a*e_a + Ki_a*I_new + Kd_a*D_a + Kp_t*e_t + Kd_t*D_t);
u     = min(max(u_raw, -Vmax), Vmax);
if u == u_raw, I_a = I_new; end

e_a_prev = e_a;  e_t_prev = e_t;
end
