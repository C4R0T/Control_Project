function s25_qlabs_run(action, runID, umax, dumax)
%S25_QLABS_RUN Run and save one Section 2.5 QLabs experiment.
% Example: s25_qlabs_run('start','M3_umax3',3,10)
%          s25_qlabs_run('wait')
%          s25_qlabs_run('finish')

here=fileparts(mfilename('fullpath')); addpath(here);
mdl='Pendulum_MPC_QLabs';
if ~bdIsLoaded(mdl), load_system(fullfile(here,[mdl '.slx'])); end
switch lower(action)
 case 'start'
    if nargin<4, error('Use start with runID, umax and dumax.'); end
    assert(ischar(runID)||isstring(runID),'runID must be text.');
    assert(~isempty(regexp(char(runID),'^[A-Za-z0-9_-]+$','once')),'runID may contain letters, digits, _ and - only.');
    p=cw_params();
    validateattributes(umax,{'numeric'},{'scalar','real','finite','positive'});
    validateattributes(dumax,{'numeric'},{'scalar','real','finite','positive'});
    cfg=struct('N',p.N_default,'Pscale',p.Pscale_default,'model',mdl, ...
        'umax',umax,'dumax',dumax,'runID',char(runID));
    assignin('base','mpcCfg',cfg);
    clear MPC_Pendulum
    MPC_Pendulum('prebuild');
    set_param(mdl,'StopTime','inf');
    set_param(mdl,'SimulationCommand','start');
    fprintf('Started %s. Now click Lift Pendulum in QLabs.\n',runID);
 case 'wait'
    t1=tic;
    while ~strcmp(get_param(mdl,'SimulationStatus'),'stopped') && toc(t1)<900
        pause(5);
    end
    fprintf('Simulation status: %s (%.0f s waited).\n',get_param(mdl,'SimulationStatus'),toc(t1));
 case 'finish'
    if ~strcmp(get_param(mdl,'SimulationStatus'),'stopped')
        set_param(mdl,'SimulationCommand','stop'); pause(1);
    end
    cfg=evalin('base','mpcCfg'); R=MPC_Pendulum('log');
    if ~isfield(R,'t0') || isnan(R.t0)
        error('Balance did not engage. No experiment file saved. Lift the pendulum and repeat.');
    end
    rawDir=fullfile(here,'raw'); dataDir=fullfile(here,'data');
    if ~isfolder(rawDir), mkdir(rawDir); end
    if ~isfolder(dataDir), mkdir(dataDir); end
    runID=cfg.runID;
    save(fullfile(rawDir,['raw_' runID '.mat']),'R','cfg');
    p=cw_params(); keep=R.t>=R.t0 & R.t<R.t0+p.Tsim;
    lg.t=R.t(keep)-R.t0; lg.x=R.x(keep,:); lg.u=R.u(keep); lg.r=R.r(keep);
    lg.solveTime=R.solveTime(keep); lg.flag=R.flag(keep);
    lg.wall=R.wall(keep)-R.wall(find(keep,1)); lg.failed=R.failed; lg.tFail=NaN;
    if R.failed
        iFail=find(~R.enabled(keep),1);
        if ~isempty(iFail), lg.tFail=lg.t(iFail); lg.u(iFail:end)=NaN; end
    end
    lg.du=[lg.u(1);diff(lg.u)];
    info=struct('runID',runID,'N',cfg.N,'Pscale',cfg.Pscale,'horizonSec',cfg.N*p.ts, ...
        'umax',cfg.umax,'dumax',cfg.dumax,'Ts',p.ts,'Q',p.Q,'R',p.R, ...
        'reference_deg',p.ref.amp_deg,'step_on_s',p.ref.t_on,'step_off_s',p.ref.t_off, ...
        'Tsim',p.Tsim,'failed',lg.failed,'tFail',lg.tFail);
    save(fullfile(dataDir,[runID '.mat']),'lg','info');
    fprintf('Saved %s: %.3f s, failed=%d, umax=%.3f, dumax=%.3f\n', ...
        fullfile(dataDir,[runID '.mat']),lg.t(end),lg.failed,cfg.umax,cfg.dumax);
 otherwise
    error('Action must be start, wait or finish.');
end
end
