clear; 
clc; 
close all;
% Part B: PID control of a second-order system using a loop and ode45
% system parameters and initial conditions
dt = 0.001; % Time step
t_end = 2; % Simulation duration
t_span = 0:dt:t_end;      
N = length(t_span);

r = 1; % Step reference input
X_current = [0; 0]; % Zero initial conditions: [x; x_dot]

% PID gains
Kp = 10;
Ki = 100;
Kd = 1;

% PID variables
E_int = 0; % Integral of error
e_prev = r - X_current(1); % Previous error

% arrays to store results for plotting
x_history = zeros(1, N);
u_history = zeros(1, N);

for k = 1:(N-1)
    % current error
    e = r - X_current(1);
    
    % PID terms
    E_int = E_int + (e * dt); % Forward Euler integration
    e_dot = (e - e_prev) / dt; % Backward difference for derivative
    
    % control signal u
    u = Kp*e + Ki*E_int + Kd*e_dot;
    
    % current values for plotting
    x_history(k) = X_current(1);
    u_history(k) = u;
    
    % simulate the plant for one time step using ode45
    t_interval = [t_span(k), t_span(k+1)];
    [~, X_out] = ode45(@(t, x) plant_dynamics(t, x, u), t_interval, X_current);
    
    % update state and error for the next iteration
    X_current = X_out(end, :)'; 
    e_prev = e;
end

x_history(N) = X_current(1);
u_history(N) = u; 
figure;

subplot(2,1,1);
plot(t_span, x_history, 'b', 'LineWidth', 1.5); hold on;
plot(t_span, r*ones(size(t_span)), 'r--', 'LineWidth', 1.5);
title('System Response with PID Control');
xlabel('Time (s)');
ylabel('Position (x)');
legend('System Position (x)', 'Reference (r)', 'Location', 'Southeast');
grid on;

subplot(2,1,2);
plot(t_span, u_history, 'g', 'LineWidth', 1.2);
title('Control Effort (u)');
xlabel('Time (s)');
ylabel('Control Input (u)');
grid on;

function dxdt = plant_dynamics(~, x, u)
    dxdt = zeros(2, 1);
    dxdt(1) = x(2); 
    dxdt(2) = (1/0.01) * (u - 0.1*x(2) - x(1));
end