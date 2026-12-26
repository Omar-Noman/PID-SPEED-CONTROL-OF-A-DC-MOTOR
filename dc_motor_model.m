%% dc_motor_model.m
% Physical model, state-space representation, and transfer function
clear; clc;

% DC motor parameters
R  = 1.0;    % Armature resistance [ohm]
L  = 0.5;    % Armature inductance [H]
Kt = 0.01;   % Torque constant [N*m/A]
Ke = 0.01;   % Back-EMF constant [V*s/rad]
J  = 0.01;   % Rotor inertia [kg*m^2]
B  = 0.1;    % Viscous friction [N*m*s/rad]

% State-space matrices: x = [ia; omega], u = Va, d = TL, y = omega
A  = [-R/L, -Ke/L; Kt/J, -B/J];
Bu = [1/L; 0];
Bd = [0; -1/J];
C  = [0, 1];
Du = 0;
Dd = 0;

sys_ss = ss(A, Bu, C, Du);

disp('--- State-Space Matrix A ---'); disp(A);
disp('--- Open-Loop Eigenvalues ---'); disp(eig(A));

% Un-normalized transfer function (matches Simulink Transfer Fcn block)
num = [0.01];
den = [0.005 0.06 0.1001];
G = tf(num, den);

disp('--- Transfer Function G(s) = Omega(s)/Va(s) ---'); disp(G);
disp('--- Open-Loop Poles ---'); disp(pole(G));
disp('--- Open-Loop Zeros ---'); disp(zero(G));
disp('--- DC Gain [(rad/s)/V] ---'); disp(dcgain(G));
