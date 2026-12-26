%% plot_bode_margins.m
% Bode plot and stability margins for filtered PID open loop
clear; clc; close all;

G = tf([0.01], [0.005 0.06 0.1001]);
K = 2.665869;
Kd = K;
Kp = 17 * K;
Ki = 60 * K;
N  = 100;   % Derivative filter [rad/s]

Cfb = pid(Kp, Ki, Kd, 1/N);
OL  = Cfb * G;

[Gm, Pm, Wcg, Wcp] = margin(OL);
fprintf('Gain Margin: %.2f (at %.2f rad/s)\n', Gm, Wcg);
fprintf('Phase Margin: %.2f deg (at %.2f rad/s)\n', Pm, Wcp);

figure;
margin(OL);
grid on;
title('Bode Response of Filtered PID Open Loop C(s)G(s)');
