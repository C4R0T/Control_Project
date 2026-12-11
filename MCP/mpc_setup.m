%% CONSTRAINED MPC SETUP
% Run this script BEFORE starting the Simulink model.
% Re-run whenever the MPC parameters are changed.

%% 1. Load the plant model

pendulum_model

% Clear previous YALMIP variables
yalmip('clear');


%% 2. Define the MPC parameters

nx = 4;                  % Number of states
nu = 1;                  % Number of control inputs

N = 300;                  % Prediction horizon


Q = diag([10 100 1 1]);  % State weighting matrix
R = 1;                   % Input weighting matrix

% Terminal cost from the discrete Riccati equation
[~, P, ~] = dlqr(A, B, Q, R);


%% 3. Define the constraints

umax = 5;                % Maximum motor voltage [V]
umin = -umax;

dumax = 10;             % Maximum voltage change [V/sample]
dumin = -dumax;

% Existing Simulink voltage limit is +/-10 V
assert(umax > 0 && umax <= 10);
assert(dumax > 0);


%% 4. Declare YALMIP decision variables

% Predicted state trajectory
X = sdpvar(nx, N+1, 'full');

% Predicted control input trajectory
U = sdpvar(nu, N, 'full');

% Parameters that change at each sampling step
x0 = sdpvar(nx, 1, 'full');
u_prev = sdpvar(nu, 1, 'full');


%% 5. Initialise objective and constraints

objective = 0;

constraints = [];

% Initial predicted state equals measured state
constraints = [constraints, X(:,1) == x0];


%% 6. Formulate the optimisation problem

for k = 1:N

    % Discrete-time system dynamics
    constraints = [constraints, ...
        X(:,k+1) == Ad*X(:,k) + Bd*U(:,k)];

    % Input magnitude constraints
    constraints = [constraints, ...
        umin <= U(:,k) <= umax];

    % Calculate change in voltage
    if k == 1

        % Compare with the last applied voltage
        du = U(:,k) - u_prev;

    else

        % Compare with the previous predicted voltage
        du = U(:,k) - U(:,k-1);

    end

    % Input-rate constraints
    constraints = [constraints, ...
        dumin <= du <= dumax];

    % Accumulate stage cost
    objective = objective ...
        + X(:,k)'*Q*X(:,k) ...
        + U(:,k)'*R*U(:,k);

end


%% 7. Terminal cost

objective = objective ...
    + X(:,N+1)'*P*X(:,N+1);


%% 8. Configure the solver

options = sdpsettings( ...
    'solver', 'quadprog', ...
    'verbose', 0);


%% 9. Test the optimisation before compiling it

x_test = [0; deg2rad(2); 0; 0];

test_constraints = [constraints, ...
    x0 == x_test, u_prev == 0];

diagnostics = optimize( ...
    test_constraints, objective, options);

assert(diagnostics.problem == 0, ...
    yalmiperror(diagnostics.problem));


%% 10. Construct the MPC optimizer

% Global variables shared with mpc_step.m
global MPC_controller MPC_umax

MPC_umax = umax;

MPC_controller = optimizer( ...
    constraints, ...
    objective, ...
    options, ...
    [x0; u_prev], ...
    U(:,1));


%% 11. Test the compiled controller

[u_test, problem] = MPC_controller{[x_test; 0]};

assert(problem == 0, yalmiperror(problem));

fprintf('MPC controller successfully constructed.\n');
fprintf('Prediction horizon: %d\n', N);
fprintf('Sampling time: %.4f s\n', ts);
fprintf('Maximum voltage: %.2f V\n', umax);
fprintf('Maximum voltage change: %.2f V/sample\n', dumax);
fprintf('Test control voltage: %.6f V\n', u_test);
