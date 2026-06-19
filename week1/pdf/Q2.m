% MATLAB code to solve Question 2: Drone hover analysis

% Define omega range (extend to show both conditions)
omega = linspace(1, 5000, 1000); % rad/s (start from 1 to avoid division by zero)

% Thrust and drag torque as functions of omega
F = (omega/1000).^2;          % thrust in N
D = 2*(omega/1000).^2;        % drag torque in N*m

% Torque capabilities for three motors (functions of omega)
tau1 = 40./omega;   % motor 1: 40/omega
tau2 = 30./omega;   % motor 2: 30/omega
tau3 = 20./omega;   % motor 3: 20/omega

% Hover thrust line
F_hover = 10; % N

% Create plot
figure;
hold on;
plot(omega, F, 'k', 'LineWidth', 2, 'DisplayName', 'Thrust F(omega) = (omega/1000)^2');
plot(omega, D, 'm--', 'LineWidth', 2, 'DisplayName', 'Drag Torque D(omega) = 2(omega/1000)^2');
plot(omega, tau1, 'r', 'LineWidth', 2, 'DisplayName', 'Torque tau1(omega) = 40/omega');
plot(omega, tau2, 'b', 'LineWidth', 2, 'DisplayName', 'Torque tau2(omega) = 30/omega');
plot(omega, tau3, 'g', 'LineWidth', 2, 'DisplayName', 'Torque tau3(omega) = 20/omega');
yline(F_hover, 'k--', 'Hover thrust = 10 N', 'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'left');

xlabel('Angular velocity omega (rad/s)');
ylabel('Magnitude');
title('Thrust and Torque Curves vs. omega - Drone Hover Analysis');
legend show;
grid on;
hold off;

% Identify viable omega ranges for each motor (both conditions must be satisfied)
viable1 = omega(F >= F_hover & tau1 >= D);
viable2 = omega(F >= F_hover & tau2 >= D);
viable3 = omega(F >= F_hover & tau3 >= D);

% Display results (with check for empty arrays) - FIXED: use ~isempty() instead of !isempty()
fprintf('\n=== Motor Hover Analysis ===\n');

if ~isempty(viable1)
    fprintf('Motor 1 viable omega range: [%g, %g] rad/s\n', viable1(1), viable1(end));
else
    fprintf('Motor 1: NO viable omega range (cannot hover)\n');
end

if ~isempty(viable2)
    fprintf('Motor 2 viable omega range: [%g, %g] rad/s\n', viable2(1), viable2(end));
else
    fprintf('Motor 2: NO viable omega range (cannot hover)\n');
end

if ~isempty(viable3)
    fprintf('Motor 3 viable omega range: [%g, %g] rad/s\n', viable3(1), viable3(end));
else
    fprintf('Motor 3: NO viable omega range (cannot hover)\n');
end

% Analytical justification
fprintf('\n=== Analytical Justification ===\n');

% Thrust condition: F >= 10
omega_thrust_min = 1000 * sqrt(F_hover);
fprintf('\nThrust condition (F >= 10 N): omega >= %g rad/s\n', omega_thrust_min);

% Drag torque at hover
D_hover = 2 * F_hover;
fprintf('Drag torque at hover: D = %g N*m\n', D_hover);

fprintf('\nAt hover omega = %g rad/s:\n', omega_thrust_min);
fprintf('  Drag torque D = %g N*m\n', D_hover);
fprintf('  Motor 1 torque tau1 = %g N*m\n', 40/omega_thrust_min);
fprintf('  Motor 2 torque tau2 = %g N*m\n', 30/omega_thrust_min);
fprintf('  Motor 3 torque tau3 = %g N*m\n', 20/omega_thrust_min);

fprintf('\n=== Conclusion ===\n');
if isempty(viable1) && isempty(viable2) && isempty(viable3)
    fprintf('NO motor can provide sufficient torque at hover.\n');
    fprintf('Justification: At hover (omega = %g rad/s), all motor torques are much less than drag torque D = %g N*m:\n', omega_thrust_min, D_hover);
    fprintf('  tau1 = %g N*m < D (fails)\n', 40/omega_thrust_min);
    fprintf('  tau2 = %g N*m < D (fails)\n', 30/omega_thrust_min);
    fprintf('  tau3 = %g N*m < D (fails)\n', 20/omega_thrust_min);
end