%% linear_step_response.m
% Linear (unsaturated) unit-step response and performance metrics
clear; clc; close all;

G = tf([0.01], [0.005 0.06 0.1001]);
K = 2.665869;
Kd = K;
Kp = 17 * K;
Ki = 60 * K;
N  = 100;

% 2-DOF filtered PID (b = 1, c = 0: derivative on measurement)
C_2dof = pid2(Kp, Ki, Kd, 1/N, 1, 0);
CL = feedback(C_2dof(1) * G, C_2dof(2));  % Closed-loop transfer function

[y, t] = step(CL, 3.0);
info = stepinfo(y, t);
disp('--- Unsaturated Step-Response Metrics ---');
disp(info);
fprintf('Steady-State Error: %.5f%%\n', abs(1 - y(end)) * 100);

figure;
plot(t, y, 'LineWidth', 1.8); hold on;
yline(1.0, 'k--', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('Angular Speed (rad/s)');
title('Unsaturated Unit-Step Response (Filtered 2-DOF PID)');
grid on;
