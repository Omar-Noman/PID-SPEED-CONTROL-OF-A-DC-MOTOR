%% disturbance_rejection.m
% Load-torque disturbance rejection test (0.02 N*m at t = 2 s)
clear; clc; close all;

R=1.0; L=0.5; Kt=0.01; Ke=0.01; J=0.01; B=0.1;
K=2.665869; Kd=K; Kp=17*K; Ki=60*K; N=100; aw_gain=10.0;
TL_step = 0.02; TL_time = 2.0;

rhs = @(t, x) dc_dist_rhs(t, x, R, L, Kt, Ke, J, B, Kp, Ki, Kd, N, aw_gain, TL_step, TL_time);
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);
[t, x] = ode45(rhs, [0 6], zeros(4,1), opts);

figure;
plot(t, x(:,2), 'LineWidth', 1.8); hold on;
yline(1.0, 'k--', 'LineWidth', 1);
xline(TL_time, 'r:', 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('Angular Speed (rad/s)');
title('Load-Disturbance Rejection (0.02 N\cdotm Step Torque at t = 2 s)');
legend('Motor speed', 'Reference = 1 rad/s', 'Load torque applied', 'Location', 'southeast');
grid on;

function dx = dc_dist_rhs(t, x, R, L, Kt, Ke, J, B, Kp, Ki, Kd, N, aw_gain, TL_step, TL_time)
ia = x(1); omega = x(2); xi = x(3); xd = x(4);
e = 1.0 - omega;
dxd = N * (omega - xd);
u_raw = Kp*e + Ki*xi - Kd*dxd;
u = min(max(u_raw, 0), 24);
dxi = e + (aw_gain / Ki) * (u - u_raw);
TL = TL_step * (t >= TL_time);
dia = (-R*ia - Ke*omega + u) / L;
domega = (Kt*ia - B*omega - TL) / J;
dx = [dia; domega; dxi; dxd];
end
