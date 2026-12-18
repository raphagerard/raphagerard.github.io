clear;
clc;
close all;

dt = 0.005;
t_end = 5; 
tin = 0:dt:t_end;

%% Scenario 1: small deviation (3.2 rad), no control
fin1 = zeros(size(tin)); 
[t1, x1, th1, u1] = pendulumSim(tin, fin1, false, 3.2);

figure('Name', 'Scenario 1: No Control');
subplot(2,1,1); plot(t1, th1, 'r', 'LineWidth', 1.5); hold on;
plot(t1, pi*ones(size(t1)), 'k--');
title('Scenario 1: No Control (\theta_0 = 3.2 rad)'); 
ylabel('\theta (rad)'); grid on; legend('\theta', 'Reference (\pi)');
subplot(2,1,2); plot(t1, x1, 'b', 'LineWidth', 1.5);
ylabel('Position x (m)'); xlabel('Time (s)'); grid on;

%% Scenario 2: small deviation (3.2 rad), with PID
fin2 = zeros(size(tin));
[t2, x2, th2, u2] = pendulumSim(tin, fin2, true, 3.2);

figure('Name', 'Scenario 2: PID Control');
subplot(3,1,1); plot(t2, th2, 'r', 'LineWidth', 1.5); hold on;
plot(t2, pi*ones(size(t2)), 'k--');
title('Scenario 2: PID Control (\theta_0 = 3.2 rad)'); 
ylabel('\theta (rad)'); grid on; legend('\theta', 'Reference (\pi)');
subplot(3,1,2); plot(t2, x2, 'b', 'LineWidth', 1.5);
ylabel('Position x (m)'); grid on;
subplot(3,1,3); plot(t2, u2, 'g', 'LineWidth', 1.5);
ylabel('Control u (N)'); xlabel('Time (s)'); grid on;

%% Scenario 3: 10N impulse, with PID
% Start upright (theta0 = pi), apply 10N force from t=1 to t=1.1
fin3 = zeros(size(tin));
fin3(tin >= 1 & tin <= 1.1) = 10; 
[t3, x3, th3, u3] = pendulumSim(tin, fin3, true, pi);

figure('Name', 'Scenario 3: Impulse Disturbance');
subplot(3,1,1); plot(t3, th3, 'r', 'LineWidth', 1.5); hold on;
plot(t3, pi*ones(size(t3)), 'k--');
title('Scenario 3: PID Control with 10 N Impulse Disturbance'); 
ylabel('\theta (rad)'); grid on; legend('\theta', 'Reference (\pi)');
subplot(3,1,2); plot(t3, x3, 'b', 'LineWidth', 1.5);
ylabel('Position x (m)'); grid on;
subplot(3,1,3); plot(t3, u3, 'g', 'LineWidth', 1.5); hold on;
plot(t3, fin3, 'm--', 'LineWidth', 1.5);
ylabel('Forces (N)'); xlabel('Time (s)'); grid on;
legend('Control Effort (u)', 'Disturbance (w)');