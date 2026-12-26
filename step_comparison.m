%% step_comparison_targets.m
% Compares Original Plant, Target 2nd-Order Specs, and Filtered PID
clear; clc; close all;

% Exact un-normalized DC motor transfer function
G = tf([0.01], [0.005 0.06 0.1001]);

% Root-locus PID parameters
K  = 2.665869;
Kd = K;
Kp = 17 * K;
Ki = 60 * K;
N  = 100;

% 1-DOF Filtered PID for direct step comparison
C_pid = pid(Kp, Ki, Kd, 1/N);
CL_pid = feedback(C_pid * G, 1);

% Target 2nd-order reference models (zeta = 0.70)
wn_ts = 3.8;  % Target settling time
sys_ts = tf([wn_ts^2], [1, 2*0.7*wn_ts, wn_ts^2]);

wn_tr = 5.4;  % Target rise time
sys_tr = tf([wn_tr^2], [1, 2*0.7*wn_tr, wn_tr^2]);

% Plot all four curves
t = 0:0.005:3.5;
figure;
step(sys_ts, sys_tr, G, CL_pid, t);
legend('Target Settling Time', 'Target Rise Time', 'Original Plant G(s)', 'PID Controller (Filtered)', ...
    'Location', 'east');
title('Step Response');
xlabel('Time (seconds)');
ylabel('Amplitude (rad/s)');
grid on;
