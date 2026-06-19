%% Quadcopter Altitude Coarse-to-Fine Search
clear; clc;

% --- Fixed Parameters ---
Kp = 100.0;          
Kd = 15.0;           
thrust_limit = 40.0; 
g = 9.81;            
target_height = 1.0; 
dt = 0.005;          
t = 0:dt:5.0;

%% ========================================================================
%  STAGE 1: COARSE SEARCH (Big steps to locate the boundary neighborhood)
%  ========================================================================
fprintf('--- STAGE 1: COARSE SEARCH ---\n');
fprintf('Mass (kg) | Rise Time (s)\n');
fprintf('------------------------\n');

coarse_mass = 1.0;
coarse_step = 1.0; % Massive steps (1 kg increments)
last_valid_coarse_mass = 1.0;

while coarse_mass < 20.0
    rise_time = simulate_drone(coarse_mass, Kp, Kd, thrust_limit, g, target_height, t, dt);
    
    if rise_time <= 1.0
        fprintf('%*.2f      | %.3f (Valid)\n', 5, coarse_mass, rise_time);
        last_valid_coarse_mass = coarse_mass;
        coarse_mass = coarse_mass + coarse_step;
    else
        fprintf('%*.2f      | %.3f (Exceeded Limit)\n', 5, coarse_mass, rise_time);
        break; % Boundary found!
    end
end

%% ========================================================================
%  STAGE 2: FINE SEARCH (Small steps inside the discovered boundary)
%  =======================================================================
fprintf('\n--- STAGE 2: FINE SEARCH ---\n');
fprintf('Starting fine scan from %.2f kg...\n', last_valid_coarse_mass);
fprintf('------------------------\n');

% Start right after your last known valid coarse point
fine_mass = last_valid_coarse_mass + 0.1; 
fine_step = 0.01; % Tiny steps (10 gram increments) for pinpoint accuracy
max_exact_mass = last_valid_coarse_mass;

while fine_mass < coarse_mass
    rise_time = simulate_drone(fine_mass, Kp, Kd, thrust_limit, g, target_height, t, dt);
    
    if rise_time <= 1.0
        fprintf('%*.2f      | %.3f\n', 5, fine_mass, rise_time);
        max_exact_mass = fine_mass; % Save the highly precise maximum
        fine_mass = fine_mass + fine_step;
    else
        fprintf('%*.2f      | %.3f (Limit Hit!)\n', 5, fine_mass, rise_time);
        break; % Stop completely
    end
end

fprintf('------------------------\n');
fprintf('EXACT MAXIMUM ALLOWABLE MASS: %.2f kg\n', max_exact_mass);


%% ========================================================================
%  HELPER FUNCTION: SIMULATION PLANT ENGINE
%  ========================================================================
function rise_time = simulate_drone(mass, Kp, Kd, thrust_limit, g, target_height, t, dt)
    z = 0.0; v = 0.0;
    t_10 = []; t_90 = [];
    
    for i = 1:length(t)
        error = target_height - z;
        deriv = -v;
        
        u = Kp * error + Kd * deriv;
        total_thrust = u + (mass * g);
        
        % Hard Saturation Clipping
        if total_thrust > thrust_limit,     total_thrust = thrust_limit;
        elseif total_thrust < 0,            total_thrust = 0.0;
        end
        
        accel = (total_thrust - (mass * g)) / mass;
        v = v + accel * dt;
        z = z + v * dt;
        
        if isempty(t_10) && (z >= 0.1 * target_height), t_10 = t(i); end
        if isempty(t_90) && (z >= 0.9 * target_height)
            t_90 = t(i); 
            break; 
        end
    end
    
    if ~isempty(t_90)
        rise_time = t_90 - t_10;
    else
        rise_time = Inf; % Fails to reach target profile
    end
end