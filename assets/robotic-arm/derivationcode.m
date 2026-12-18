clc;
clear; 

% Define physical link lengths (in inches)
l1 = 3.125;
l2 = 1.75;
l3 = 3.25;
l4 = 1.5;

% Define physical servo motor limits (in degrees)
theta1_min = 45;
theta1_max = 190;
theta2_min = -40;
theta2_max = 70;

% Create grid of rx and ry coordinates
[rx, ry] = meshgrid(-8:0.05:8, -8:0.05:8);

% Apply derivations
a = rx - l4;
b = ry;
c = sqrt(a.^2 + b.^2);

% Calculate arguments inside inverse cosine functions
arg_A = (l1^2 + l3^2 - c.^2) ./ (2*l3*l1);
arg_B = (c.^2 + l1^2 - l3^2) ./ (2*c.*l1);

% Filter for geometrically valid points (law of cosines limits)
geom_valid = (arg_A > -1) & (arg_A <= 1) & (arg_B >= -1) & (arg_B <= 1);

% Get geometrically valid coordinates
valid_rx = rx(geom_valid);
valid_ry = ry(geom_valid);
valid_a = a(geom_valid);
valid_b = b(geom_valid);
valid_c = c(geom_valid);
valid_arg_A = arg_A(geom_valid);
valid_arg_B = arg_B(geom_valid);

% Calculate actual servo motor angles (in degrees) for valid points
theta3 = atan2d(valid_b, valid_a);
A_deg = acosd(valid_arg_A);
B_deg = acosd(valid_arg_B);

theta1 = 180 - B_deg - theta3;
theta2 = theta1 - A_deg;

% Filter for physically reachable points
phys_valid = (theta1 >= theta1_min) & (theta1 <= theta1_max) & (theta2 > theta2_min) & (theta2 <= theta2_max);

% Plot physically constrained space
figure;
scatter(valid_rx(phys_valid), valid_ry(phys_valid), 5, 'b', 'filled');
title('Physically reachable space (with servo limits)');
xlabel('r_x position (inches)');
ylabel('r_y position (inches)');
axis equal;
grid on;