function p = qube_params()
p.Rm = 8.4;   p.km = 0.042;  p.g = 9.81;  p.ts = 0.002;
p.mr = 0.095; p.Lr = 0.085;  p.Dr = 0.0015;  p.Jr = p.mr*p.Lr^2/12;
p.mp = 0.024; p.Lp = 0.129;  p.Dp = 0.0005;  p.Jp = p.mp*p.Lp^2/12;
end
