%% plot_root_locus.m
% Root-locus design for PID controller with zeros at -5 and -12 rad/s
clear; clc; close all;

G = tf([0.01], [0.005 0.06 0.1001]);
L0 = G * tf([1 17 60], [1 0]);

K = 2.665869;
Kd = K;
Kp = 17 * K;
Ki = 60 * K;

ideal_poles = pole(feedback(K * L0, 1));
disp('--- Selected Ideal Closed-Loop Poles ---');
disp(ideal_poles);

figure;
rlocus(L0);
hold on;
sgrid([0.6, 0.7, 0.8], []);
plot(real(ideal_poles), imag(ideal_poles), 'ro', 'MarkerSize', 9, 'LineWidth', 2);
xlim([-18, 0.5]); ylim([-12, 12]);
title('PID Root Locus with Damping-Ratio Boundaries (0.6 - 0.8)');
xlabel('Real Axis (1/s)'); ylabel('Imaginary Axis (1/s)');
grid on;
