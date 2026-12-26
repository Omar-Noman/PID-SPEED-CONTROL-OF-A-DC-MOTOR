%% compare_3subplot.m
% 3-subplot stacked comparison: Root-Locus PID vs. MATLAB pidtune (0-24 V)
clear; clc; close all;

R=1.0; L=0.5; Kt=0.01; Ke=0.01; J=0.01; B=0.1;
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);

% Loop 1: Manual Root-Locus Filtered PID
Kp1 = 45.3198; Ki1 = 159.952; Kd1 = 2.665869; N1 = 100;
rhs1 = @(t,x) dc_sat_rhs(x, R, L, Kt, Ke, J, B, Kp1, Ki1, Kd1, N1, 10.0);
[t1, x1] = ode45(rhs1, [0 2], zeros(4,1), opts);
u1 = min(max(Kp1*(1-x1(:,2)) + Ki1*x1(:,3) - Kd1*N1*(x1(:,2)-x1(:,4)), 0), 24);

% Loop 2: MATLAB pidtune PIDF
Kp2 = 18.2; Ki2 = 51.3; Kd2 = 0.958; N2 = 1/0.0269;
rhs2 = @(t,x) dc_sat_rhs(x, R, L, Kt, Ke, J, B, Kp2, Ki2, Kd2, N2, 10.0);
[t2, x2] = ode45(rhs2, [0 2], zeros(4,1), opts);
u2 = min(max(Kp2*(1-x2(:,2)) + Ki2*x2(:,3) - Kd2*N2*(x2(:,2)-x2(:,4)), 0), 24);

figure;
subplot(3,1,1);
plot(t1, x1(:,1), 'b', 'LineWidth', 1.6); hold on;
plot(t2, x2(:,1), 'r--', 'LineWidth', 1.4);
ylabel('Current (A)');
title('Comparison Waveforms: Root-Locus PID vs. MATLAB PID Tuner (0-24 V)');
legend('i_a (Root-Locus PID)', 'i_a (MATLAB pidtune)');
grid on;

subplot(3,1,2);
plot(t1, x1(:,2), 'b', 'LineWidth', 1.6); hold on;
plot(t2, x2(:,2), 'r--', 'LineWidth', 1.4);
yline(1.0, 'k:', 'LineWidth', 1.1);
ylabel('Speed (rad/s)');
legend('\omega (Root-Locus PID)', '\omega (MATLAB pidtune)', 'Reference');
grid on;

subplot(3,1,3);
plot(t1, u1, 'b', 'LineWidth', 1.6); hold on;
plot(t2, u2, 'r--', 'LineWidth', 1.4);
yline(24, 'Color', [0.5 0.5 0.5], 'LineStyle', '--');
ylabel('Voltage (V)'); xlabel('Time (s)');
ylim([-1 27]);
legend('u_{sat} (Root-Locus PID)', 'u_{sat} (MATLAB pidtune)', '24 V limit');
grid on;

function dx = dc_sat_rhs(x, R, L, Kt, Ke, J, B, Kp, Ki, Kd, N, aw_gain)
ia = x(1); omega = x(2); xi = x(3); xd = x(4);
e = 1.0 - omega;
dxd = N * (omega - xd);
u_raw = Kp*e + Ki*xi - Kd*dxd;
u = min(max(u_raw, 0), 24);
dxi = e + (aw_gain / Ki) * (u - u_raw);
dia = (-R*ia - Ke*omega + u) / L;
domega = (Kt*ia - B*omega) / J;
dx = [dia; domega; dxi; dxd];
end
