function p = cw_params()
%CW_PARAMS Shared plant/controller settings for COMP0211 coursework.
% State x = [theta; alpha; theta_dot; alpha_dot], angles in rad.

p.ts = 0.002;
here = fileparts(mfilename('fullpath'));
modelCandidates = {fullfile(here,'pendulum_model.mat'), ...
    fullfile(here,'MPC','pendulum_model.mat'), ...
    fullfile(here,'MCP','pendulum_model.mat'), ...
    fullfile(fileparts(here),'MPC','pendulum_model.mat'), ...
    fullfile(fileparts(here),'MCP','pendulum_model.mat')};
modelFile = '';
for i = 1:numel(modelCandidates)
    if isfile(modelCandidates{i}), modelFile = modelCandidates{i}; break; end
end
assert(~isempty(modelFile), ['Cannot find pendulum_model.mat. Place it beside cw_params.m ' ...
    'or in a sibling MPC/MCP folder.']);
S = load(modelFile,'A','B','ts');
assert(abs(S.ts-p.ts)<1e-12,'Team model sampling time does not match 0.002 s.');
p.Ad = S.A; p.Bd = S.B(:);
p.Ac = (p.Ad-eye(4))/p.ts; p.Bc = p.Bd/p.ts;
p.Cr = [1 0 0 0];
if abs(p.Ad(3,2)-0.1103)>5e-4 || abs(p.Bd(3)-0.0412)>5e-4
    warning('Model check differs from coursework reference: Ad(3,2)=%.4f, Bd(3)=%.4f.',p.Ad(3,2),p.Bd(3));
end
p.Q = diag([10 100 1 1]);
p.R = 1;
p.umax = 5;
p.dumax = 10;
p.solver = 'quadprog';
p.N_default = 50; p.Pscale_default = 1;
p.Tsim = 10;
p.ref.amp_deg = 30; p.ref.t_on = 3; p.ref.t_off = 7;
p.alphaFail_deg = 10;
p.metrics.band_frac = 0.05;
p.metrics.alphaBand_deg = 0.5;
p.metrics.ssWindow = 0.5;
p.metrics.smooth_n = 39;
p.plotLim.theta = [-25 40]; p.plotLim.alpha = [-12 12]; p.plotLim.du = [-5 5];
p.dataDir = fullfile(here,'data');
p.resultsDir = fullfile(here,'results');
end
