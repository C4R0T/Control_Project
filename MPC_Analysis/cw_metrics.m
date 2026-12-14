function m = cw_metrics(lg, p)
%CW_METRICS  Metrics of one QLabs run (one row of table_2_3 / table_2_4).
%   Every QLabs run has a ~13 Hz limit cycle, so the timing metrics use a
%   moving average over one cycle and are measured against the final value.

t  = lg.t(:);  x = lg.x;  u = lg.u(:);  r = lg.r(:);
ok = ~isnan(u);                                % samples before any loss of balance
du = [u(1); diff(u)];
th = rad2deg(x(:,1));  al = rad2deg(x(:,2));
amp = p.ref.amp_deg;
thS = movmean(th, p.metrics.smooth_n);
alS = movmean(al, p.metrics.smooth_n);
m.lcAlpha_deg = rmsv(al(ok) - alS(ok));        % RMS size of the limit cycle
m.lcTheta_deg = rmsv(th(ok) - thS(ok));

m.stable = ~lg.failed;
m.tFail  = NaN;  if ~m.stable, m.tFail = lg.tFail; end

% ---------- Phase 1: catching the pendulum (before the step) ----------
i1 = ok & t < p.ref.t_on;
m.alphaSettle_s = lastExit(t(i1), abs(alS(i1)) > p.metrics.alphaBand_deg);
th1 = mean(thS(i1 & t >= p.ref.t_on - p.metrics.ssWindow));   % final arm angle
m.ssErr1_deg = -th1;
m.convTime_s = lastExit(t(i1), abs(alS(i1)) > p.metrics.alphaBand_deg | ...
                               abs(thS(i1) - th1) > 1.0);     % theta within 1 deg
m.peakTheta_p1_deg = max(abs(th(i1)));

% ---------- Phase 2: arm step ----------
i2 = ok & t >= p.ref.t_on & t < p.ref.t_off;
t2 = t(i2) - p.ref.t_on;  y2 = thS(i2);
if m.stable && ~isempty(y2)
    iss = t2 >= (p.ref.t_off - p.ref.t_on - p.metrics.ssWindow);
    yF  = mean(y2(iss));                                      % final arm angle
    m.settle_s       = lastExit(t2, abs(y2 - yF) > p.metrics.band_frac*amp);
    m.rise_s         = firstCross(t2, y2, 0.9*yF) - firstCross(t2, y2, 0.1*yF);
    m.overshoot_pct  = max(0, (max(y2) - yF)/yF*100);
    m.undershoot_pct = max(0, -min(y2)/amp*100);              % wrong-way move
    m.ssErr_deg      = mean(amp - y2(iss));                   % arm error
else
    [m.settle_s, m.rise_s, m.overshoot_pct, m.undershoot_pct, m.ssErr_deg] = deal(NaN);
end

% ---------- Whole run ----------
m.rmsAlpha_deg = rmsv(al(ok));
m.peakAlpha_deg = max(abs(al(ok)));
m.rmsU_V       = rmsv(u(ok));
m.peakU_V      = max(abs(u(ok)));
m.rmsDu_V      = rmsv(du(ok));
m.maxDu_V      = max(abs(du(ok)));
m.totVarU_V    = sum(abs(du(ok)));                            % total variation of u
tol = 1e-3;
m.nUactive     = sum(abs(u(ok))  >= p.umax  - tol);           % samples on |u| limit
m.nDuActive    = sum(abs(du(ok)) >= p.dumax - tol);           % samples on |du| limit

% Realised cost per second (same Q, R as the controller)
xss = [r, zeros(numel(r),3)];
e   = x(ok,:) - xss(ok,:);
m.J = (sum(sum((e*p.Q).*e, 2)) + p.R*sum(u(ok).^2)) * p.ts / max(t(ok));

% ---------- Computation ----------
st = lg.solveTime(ok & ~isnan(lg.solveTime))*1e3;             % ms
sst = sort(st);
m.solveMean_ms = mean(st);
m.solveP95_ms  = sst(max(1, ceil(0.95*numel(sst))));
m.solveMax_ms  = max(st);
m.overrun_pct  = 100*mean(st > p.ts*1e3);                     % slower than 2 ms
m.nSolverFail  = sum(lg.flag(ok) ~= 0);
end

function ts = lastExit(t, outside)
% time after which the signal stays inside the band
if isempty(t), ts = NaN; return; end
k = find(outside, 1, 'last');
if isempty(k), ts = 0; elseif k == numel(t), ts = NaN; else, ts = t(k+1) - t(1); end
end

function tc = firstCross(t, y, level)
k = find(y >= level, 1, 'first');
if isempty(k), tc = NaN; else, tc = t(k); end
end

function v = rmsv(x)
v = sqrt(mean(x.^2));
end
