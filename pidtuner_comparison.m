%% pidtuner_comparison.m (FIXED)
clear; clc; close all;

G = tf([0.01], [0.005 0.06 0.1001]);
K = 2.665869; Kd = K; Kp = 17*K; Ki = 60*K; N = 100;

% 2-DOF PID controller (b = 1, c = 0: derivative on measurement)
C_rl = pid2(Kp, Ki, Kd, 1/N, 1, 0);
C_rl_tf = tf(C_rl);

% MATLAB pidtune (1-DOF PIDF)
[C_tune, ~] = pidtune(G, 'PIDF');

disp('--- MATLAB pidtune Gains ---');
disp(C_tune);

% Use +1 (positive feedback) because C_rl_tf(2) already contains the minus sign
T_rl   = feedback(C_rl_tf(1) * G, C_rl_tf(2), +1);
T_tune = feedback(C_tune * G, 1);

figure;
step(T_rl, T_tune, 3.0);
legend('Root-Locus 2-DOF PID', 'MATLAB pidtune (PIDF)', 'Location', 'southeast');
title('Comparison: Root-Locus PID vs. MATLAB PID Tuner');
grid on;
