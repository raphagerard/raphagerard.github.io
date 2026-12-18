clear;
clc;
close all;

% system parameters
p.M = 0.5;
p.m = 0.2;
p.b = 0.1;
p.l = 0.3;
p.I = 0.006;
p.g = 9.81;

% simulation setup
tspan = [0 5]; % 5 seconds to view the free-fall dynamics

y0 = [0; 0; 3.2; 0]; 

% simulate using ode45
[t, y] = ode45(@(t, y) pendulum_dynamics(t, y, p), tspan, y0);

figure;

% pendulum angle plot
subplot(2,1,1);
plot(t, y(:,3), 'r', 'LineWidth', 1.5);
title('Free Response: Pendulum Angle (\theta)');
xlabel('Time (s)');
ylabel('Angle (rad)');
grid on;

% cart position plot
subplot(2,1,2);
plot(t, y(:,1), 'b', 'LineWidth', 1.5);
title('Free Response: Cart Position (x)');
xlabel('Time (s)');
ylabel('Position (m)');
grid on;


% dynamics function
function dydt = pendulum_dynamics(~, y, p)
    x_dot     = y(2);
    theta     = y(3);
    theta_dot = y(4);

    % precompute sine and cosine
    c_theta = cos(theta);
    s_theta = sin(theta);

    % define the mass matrix
    A = [p.M + p.m,             p.m * p.l * c_theta;
         p.m * p.l * c_theta,   p.I + p.m * p.l^2];

    % define the forces vector
    B = [-p.b * x_dot + p.m * p.l * theta_dot^2 * s_theta;
         -p.m * p.g * p.l * s_theta];

    % solve for accelerations
    accel = A \ B;

    % output the state derivatives
    dydt = [x_dot;
            accel(1);
            theta_dot;
            accel(2)];
end