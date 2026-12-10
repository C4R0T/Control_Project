function [A, B, C, D, Ad, Bd] = qube_linear_model(p)
Jpp = p.Jp + p.mp*p.Lp^2/4;  h = p.mp*p.Lp*p.Lr/2;  J0 = p.Jr + p.mp*p.Lr^2;
M = [J0, -h; -h, Jpp];  K = [0 0; 0 p.mp*p.Lp*p.g/2];  Dm = diag([p.Dr + p.km^2/p.Rm, p.Dp]);
A = [zeros(2), eye(2); M\K, -M\Dm];  B = [0; 0; M\[p.km/p.Rm; 0]];  C = [eye(2), zeros(2)];  D = [0; 0];
E = expm([A, B; zeros(1, 5)]*p.ts);  Ad = E(1:4, 1:4);  Bd = E(1:4, 5);
end
