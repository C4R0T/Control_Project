function T = qlabs_timing_report(R)
%QLABS_TIMING_REPORT  Does QLabs wait for the controller?
%   Each 2 ms Simulink step takes longer than 2 ms of wall-clock time (the
%   solve). For candidate plant times per step tau, the model predicts alpha
%   10 steps ahead from the logged angles and inputs; the tau that fits best
%   is the plant time per step. tau near 2 ms means QLabs waits (lockstep);
%   tau near the wall-clock step means the plant runs on in real time.

on = find(R.enabled(:));
n  = on(end);
t  = R.t(1:n);  w = R.wall(1:n);  X = R.x(1:n,1:2);  U = R.u(1:n);
dtSim   = diff(t(on));
wallMed = median(diff(w(on)));

p = cw_params();
m = 5;  h = 10;                                % velocity half-window, prediction steps
ks = on(1)+m+50 : 3 : n-h-1;
taus = unique([0.5 1 1.5 2 2.5 3 4 6 8 10 1e3*wallMed 16 20]) * 1e-3;
err = zeros(size(taus));
for it = 1:numel(taus)
    tau = taus(it);
    sd = c2d(ss(p.Ac, p.Bc, eye(4), 0), tau);
    E = zeros(numel(ks), 1);
    for q = 1:numel(ks)
        k = ks(q);
        s = [X(k,:)'; (X(k+m,:) - X(k-m,:))' / (2*m*tau)];
        for j = 0:h-1, s = sd.A*s + sd.B*U(k+j); end
        E(q) = s(2) - X(k+h,2);
    end
    err(it) = sqrt(mean(E.^2));
end
[~, iBest] = min(err);

T.simStep_ms   = 1e3*median(dtSim);
T.wallStep_ms  = 1e3*wallMed;
T.solveMean_ms = 1e3*mean(R.solveTime(on), 'omitnan');
T.tau_ms       = 1e3*taus;
T.predErr_deg  = rad2deg(err);
T.bestTau_ms   = 1e3*taus(iBest);
T.lockstep     = abs(taus(iBest) - median(dtSim)) < abs(taus(iBest) - wallMed);

fprintf('Timing: Simulink step %.2f ms, wall-clock per step %.1f ms (mean solve %.1f ms)\n', ...
        T.simStep_ms, T.wallStep_ms, T.solveMean_ms);
fprintf('        plant time per step that best fits the data: %.1f ms\n', T.bestTau_ms);
if T.lockstep
    fprintf('        -> QLabs WAITS for the controller (lockstep)\n');
else
    fprintf('        -> QLabs runs in REAL TIME (input delayed)\n');
end
end
