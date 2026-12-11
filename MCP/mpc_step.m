function [u, status] = mpc_step(x, u_prev)
% MPC_STEP evaluates the MPC controller at every sampling step.
%
% The controller continuously calculates the optimal voltage.
% Simulink independently determines whether to apply it.
%
% INPUTS:
% x      = [theta; alpha; theta_dot; alpha_dot]
% u_prev = most recently applied voltage
%
% OUTPUTS:
% u      = optimal motor voltage
% status = 0 if optimisation was successful

    global MPC_controller MPC_umax
    
    if abs(x(2)) <= deg2rad(11)
        % Ensure correct dimensions and data types
        x = double(x(:));
        u_prev = double(u_prev);
    
        % Check that the controller has been initialised
        if isempty(MPC_controller)
            error('Run mpc_setup.m before starting Simulink.');
        end
    
        % Check for invalid measurements
        if any(~isfinite(x)) || ~isfinite(u_prev)
            u = 0;
            status = 99;
            return;
        end
    
        % Solve MPC regardless of the pendulum angle
        [u_opt, problem] = MPC_controller{[x; u_prev]};
    
        % Check optimisation status
        if problem == 0 && isfinite(u_opt)
    
            u = double(u_opt);
            status = 0;
    
        else
    
            % Output zero voltage if optimisation fails
            u = 0;
            status = double(problem);
    
            if status == 0
                status = 99;
            end
    
        end
    else
        u = 0;
        status = 0;
    end
end