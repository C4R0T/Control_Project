function qlabs_run(action, N, Pscale, extra)
%QLABS_RUN  Record one QLabs run of Pendulum_MPC_QLabs.slx (needs YALMIP).
%   Open QLabs (Qube 3 - Pendulum workspace) first, then:
%   qlabs_run('start', N, Pscale)    build the MPC and start the model,
%                                    then press "Lift Pendulum" in QLabs
%   qlabs_run('wait')                wait until the run stops by itself
%   qlabs_run('finish', N, Pscale)   save data/N<N>_P<Pscale>.mat and
%                                    check that QLabs waited for the controller
%   Pscale = 1 uses P = P_LQR, Pscale = 0 no terminal cost.
%   The run stops p.Tsim seconds after balance engages, or when it falls.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root);  addpath(here);
mdl  = 'Pendulum_MPC_QLabs';
if ~bdIsLoaded(mdl), load_system(fullfile(here, [mdl '.slx'])); end

switch lower(action)
    case 'start'
        assert(~isempty(which('yalmip')), 'Add YALMIP to the MATLAB path first.');
        cfg = struct('N', N, 'Pscale', Pscale, 'model', mdl);
        if nargin >= 4                         % diagnostic options: Bscale, delay
            for f = fieldnames(extra)', cfg.(f{1}) = extra.(f{1}); end
        end
        assignin('base', 'mpcCfg', cfg);
        clear MPC_Pendulum                     % rebuild with the new settings
        MPC_Pendulum('prebuild');              % build before QLabs connects
        set_param(mdl, 'StopTime', 'inf');
        set_param(mdl, 'SimulationCommand', 'start');
        fprintf('>>> %s running. Press "Lift Pendulum" in QLabs.\n', cw_run_name(N, Pscale));

    case 'wait'
        t1 = tic;
        while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped') && toc(t1) < 900
            pause(10);
        end
        fprintf('%s after %.0f s\n', get_param(mdl, 'SimulationStatus'), toc(t1));

    case 'finish'
        if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
            set_param(mdl, 'SimulationCommand', 'stop');
            pause(1);
        end
        R = MPC_Pendulum('log');
        d = fullfile(root, 'data', 'raw');
        if ~isfolder(d), mkdir(d); end
        save(fullfile(d, ['raw_' cw_run_name(N, Pscale) '.mat']), 'R');
        if isfield(R, 't0') && ~isnan(R.t0)
            cw_save_qlabs_run(N, Pscale);
            qlabs_timing_report(R);
        else
            fprintf('Balance never engaged (pendulum not lifted?).\n');
        end

    otherwise
        error('action must be start, wait or finish');
end
end
