
function [u, status] = mpc_step(x, u_prev)
% MPC_STEP Evaluate the constrained MPC controller.
%
% INPUTS:
% x      = [theta; alpha; theta_dot; alpha_dot]
% u_prev = most recently applied motor voltage
%
% OUTPUTS:
% u      = optimal control voltage
% status =  0: successful optimisation
%          -1: balance control disabled
%          >0: solver failure (normally positive)

    global MPC_controller MPC_umax

    % Ensure that the state is a column vector
    x = double(x(:));
    u_prev = double(u_prev);

    % Check that the controller has been initialised
    if isempty(MPC_controller)
        error('Run mpc_setup.m before starting Simulink.');
    end

    % Do not calculate MPC when the pendulum is
    % outside the existing balance-enable region
    if abs(x(2)) > 10*pi/180
        u = 0;
        status = -1;
        return;
    end

    % Evaluate the pre-constructed optimisation problem
    [u_opt, problem] = MPC_controller{[x; u_prev]};

    % Check whether the optimisation was successful
    if problem == 0 && isfinite(u_opt)

        % Apply the first optimal control input
        u = double(u_opt);
        status = 0;

    else

        % Temporary fallback: hold the last voltage,
        % within the configured magnitude limits
        u = min(max(u_prev, -MPC_umax), MPC_umax);

        status = double(problem);

        if status <= 0
            status = 99;
        end

    end

end
