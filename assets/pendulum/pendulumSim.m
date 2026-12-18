function [tout, xout, thout, uout] = pendulumSim(tin, fin, use_pid, theta0)
    % pendulumSim: Simulates the inverted pendulum using a discrete loop and ode45.
    % Optional inputs allow toggling PID control and setting initial conditions.

    % Handle optional arguments
    if nargin < 3; use_pid = false; end
    if nargin < 4; theta0 = pi; end % Default to upright position

    % System Parameters (from the prompt)
    p.M = 0.5;
    p.m = 0.2;
    p.b = 0.1;
    p.l = 0.3; 
    p.I = 0.006;
    p.g = 9.81;

    dt = tin(2) - tin(1);
    N = length(tin);

    % Preallocate output arrays
    tout = tin(:);
    xout = zeros(N, 1);
    thout = zeros(N, 1);
    uout = zeros(N, 1);

    % PID Gains (Tuned to keep theta at pi)
    Kp = 150;
    Ki = 2;
    Kd = 25;

    % Initial Conditions: [x; x_dot; theta; theta_dot]
    X_current = [0; 0; theta0; 0];
    
    % Initialize PID terms
    E_int = 0;
    e_prev = pi - theta0;

    % Discrete Simulation Loop
    for k = 1:N-1
        theta_curr = X_current(3);
        w = fin(k); % Current disturbance force

        % PID Controller Logic
        if use_pid
            e = pi - theta_curr;
            E_int = E_int + (e * dt);
            e_dot = (e - e_prev) / dt;
            u = Kp*e + Ki*E_int + Kd*e_dot;
            e_prev = e;
        else
            u = 0;
        end

        F = u + w; % Total force applied to cart

        % Store outputs for current step
        xout(k) = X_current(1);
        thout(k) = theta_curr;
        uout(k) = u;

        % Simulate plant for one time step using ode45
        t_interval = [tin(k), tin(k+1)];
        [~, Y_out] = ode45(@(t, y) plant_dynamics(t, y, F, p), t_interval, X_current);

        % Update state for the next loop iteration
        X_current = Y_out(end, :)';
    end

    % Record final data points
    xout(N) = X_current(1);
    thout(N) = X_current(3);
    uout(N) = uout(N-1);
end

% Helper Function: Nonlinear Equations of Motion
function dydt = plant_dynamics(~, y, F, p)
    x_dot = y(2);
    theta = y(3);
    theta_dot = y(4);

    c = cos(theta);
    s = sin(theta);

    % Construct Mass Matrix (A) and Right-Hand Side (B)
    A = [p.M + p.m,       p.m * p.l * c;
         p.m * p.l * c,   p.I + p.m * p.l^2];

    B = [F - p.b*x_dot + p.m*p.l*theta_dot^2*s;
         -p.m*p.g*p.l*s];

    % Solve for accelerations
    accel = A \ B;

    % Output state derivatives: [x_dot; x_ddot; theta_dot; theta_ddot]
    dydt = [x_dot; accel(1); theta_dot; accel(2)];
end