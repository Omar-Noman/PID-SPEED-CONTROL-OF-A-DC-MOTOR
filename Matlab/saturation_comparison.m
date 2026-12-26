%% saturation_comparison.m
% Overlay saturated (0-24 V) and unsaturated unit-step responses
clear; clc; close all;

R=1.0; L=0.5; Kt=0.01; Ke=0.01; J=0.01; B=0.1;
K=2.665869; Kd=K; Kp=17*K; Ki=60*K; N=100; aw_gain=10.0;

rhs_unsat = @(t, x) dc_rhs(t, x, R, L, Kt, Ke, J, B, Kp, Ki, Kd, N, false, aw_gain);
rhs_sat   = @(t, x) dc_rhs(t, x, R, L, Kt, Ke, J, B, Kp, Ki, Kd, N, true,  aw_gain);

opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);
[tu, xu] = ode45(rhs_unsat, [0 3], zeros(4,1), opts);
[ts, xs] = ode45(rhs_sat,   [0 3], zeros(4,1), opts);

uu = Kp*(1 - xu(:,2)) + Ki*xu(:,3) - Kd*N*(xu(:,2) - xu(:,4));
us_raw = Kp*(1 - xs(:,2)) + Ki*xs(:,3) - Kd*N*(xs(:,2) - xs(:,4));
us = min(max(us_raw, 0), 24);

figure;
subplot(2,1,1);
plot(tu, xu(:,2), 'LineWidth', 1.8); hold on;
plot(ts, xs(:,2), 'LineWidth', 1.8);
yline(1, 'k--');
ylabel('Angular Speed (rad/s)');
title('Unit-Step Tracking: Saturated vs. Unsaturated');
legend('Unsaturated', 'Saturated (0-24 V)', 'Reference = 1 rad/s', 'Location', 'southeast');
grid on;

subplot(2,1,2);
plot(tu, uu, 'LineWidth', 1.8); hold on;
plot(ts, us, 'LineWidth', 1.8);
yline(24, 'r--', 'LineWidth', 1.2);
yline(0,  'k:',  'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('Armature Voltage (V)');
title('Control Effort and Actuator Voltage Bounds');
legend('Unsaturated', 'Saturated', 'Upper bound (24 V)', 'Lower bound (0 V)');
xlim([0 2]); grid on;

function dx = dc_rhs(~, x, R, L, Kt, Ke, J, B, Kp, Ki, Kd, N, sat, aw_gain)
ia = x(1); omega = x(2); xi = x(3); xd = x(4);
e = 1.0 - omega;
dxd = N * (omega - xd);
u_raw = Kp*e + Ki*xi - Kd*dxd;
if sat
    u = min(max(u_raw, 0), 24);
    dxi = e + (aw_gain / Ki) * (u - u_raw);
else
    u = u_raw;
    dxi = e;
end
dia = (-R*ia - Ke*omega + u) / L;
domega = (Kt*ia - B*omega) / J;
dx = [dia; domega; dxi; dxd];
end
