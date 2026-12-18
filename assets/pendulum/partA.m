clear; 
clc; 

% simulation parameters
tspan = [0 2];
y0 = [0; 0]; 
u = 1; 

% system of 1st-order ODEs

odeSystem = @(t, y) [y(2); 
100 * (u - y(1) - 0.1 * y(2))];

% ODE using ode45
[t, y] = ode45(odeSystem, tspan, y0);

% response plot (x over time)
figure;
plot(t, y(:,1), 'b-', 'LineWidth', 2);
grid on;
xlabel('Time (seconds)');
ylabel('Displacement (x)');
title('Step Response of the Second-Order System (Part A)');