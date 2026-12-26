%% forward_euler_exercise.m
% Forward-Euler verification against ode45
clear; clc; close all;

R=1.0; L=0.5; Kt=0.01; Ke=0.01; J=0.01; B=0.1;
K=2.665869; Kd=K; Kp=17*K; Ki=60*K; N=100;
t_end = 2.0;

% ODE45 reference
rhs = @(t, x) [(-R*x(1) - Ke*x(2) + (Kp*(1-x(2)) + Ki*x(3) - Kd*N*(x(2)-x(4))))/L; ...
    (Kt*x(1) - B*x(2))/J; ...
    1 - x(2); ...
    N*(x(2) - x(4))];
[t_ref, x_ref] = ode45(rhs, [0 t_end], zeros(4,1), odeset('RelTol',1e-9,'AbsTol',1e-11));

figure;
plot(t_ref, x_ref(:,2), 'LineWidth', 2.2, 'DisplayName', 'ODE45 Reference');
hold on;

for h = [0.0005, 0.00025]
    t = 0:h:t_end;
    x = zeros(length(t), 4);
    for i = 1:(length(t)-1)
        ia = x(i,1); om = x(i,2); xi = x(i,3); xd = x(i,4);
        e = 1.0 - om;
        dxd = N * (om - xd);
        u = Kp*e + Ki*xi - Kd*dxd;
        dia = (-R*ia - Ke*om + u) / L;
        dom = (Kt*ia - B*om) / J;
        x(i+1,:) = x(i,:) + h * [dia, dom, e, dxd];
    end
    plot(t, x(:,2), '--', 'LineWidth', 1.4, 'DisplayName', sprintf('Forward Euler h = %.2f ms', h*1000));
end

xlabel('Time (s)'); ylabel('Angular Speed (rad/s)');
title('Forward-Euler Convergence Verification vs. ODE45');
legend('Location', 'southeast');
grid on;
