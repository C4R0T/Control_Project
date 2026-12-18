%% Check whether this folder is ready for QLabs MPC experiments.
here=fileparts(mfilename('fullpath')); addpath(here); p=cw_params();
fprintf('Model file found. Ts = %.4f s\n',p.ts);
fprintf('N=%d, Pscale=%g, QLabs model=%s.slx\n',p.N_default,p.Pscale_default,'Pendulum_MPC_QLabs');
checks={ 'yalmip', 'sdpvar', 'optimizer', 'quadprog', 'bdIsLoaded' };
for k=1:numel(checks), fprintf('%-12s : %s\n',checks{k},string(~isempty(which(checks{k})))); end
assert(isfile(fullfile(here,'Pendulum_MPC_QLabs.slx')),'Missing Pendulum_MPC_QLabs.slx');
assert(isfile(fullfile(here,'pendulum_model.mat')),'Missing pendulum_model.mat');
assert(~isempty(which('yalmip')),'YALMIP is not on MATLAB path.');
assert(~isempty(which('quadprog')),'quadprog is unavailable; check Optimization Toolbox.');
fprintf('Static setup checks passed. Open QLabs and run the pendulum workspace before experiments.\n');
