
clear all;
clc;

%% Discrete-time plant model
% States: x = [theta; theta_dot]

a  = 0.9737529086;
b  = 0.5972103248;
ts = 0.002;

A = [1 ts;
     0 a];

B = [0;
     b];

C = [1 0];

%% Observability check
O = obsv(A,C);

if rank(O) < size(A,1)
    error('System is NOT observable.');
end

%% Trial 1: Fast observer
p1 = [0.2 0.3];

L1 = place(A', C', p1)';

eigs1 = eig(A - L1*C);

%% Trial 2: Slow observer
p2 = [0.8 0.85];

L2 = place(A', C', p2)';

eigs2 = eig(A - L2*C);

%% Display results
disp('===== Trial 1 =====');
disp('Observer Gain L1 =');
disp(L1);
disp('Eigenvalues =');
disp(eigs1);

disp('===== Trial 2 =====');
disp('Observer Gain L2 =');
disp(L2);
disp('Eigenvalues =');
disp(eigs2);

