function dx = qube_nonlinear_dynamics(x, u, p)
Jpp = p.Jp + p.mp*p.Lp^2/4;  h = p.mp*p.Lp*p.Lr/2;  J0 = p.Jr + p.mp*p.Lr^2;
s = sin(x(2));  c = cos(x(2));  tau = p.km*(u - p.km*x(3))/p.Rm;
M = [J0 + Jpp*s^2, -h*c; -h*c, Jpp];
f = [tau - p.Dr*x(3) - 2*Jpp*s*c*x(3)*x(4) - h*s*x(4)^2; -p.Dp*x(4) + Jpp*s*c*x(3)^2 + p.mp*p.Lp*p.g*s/2];
dx = [x(3:4); M\f];
end
