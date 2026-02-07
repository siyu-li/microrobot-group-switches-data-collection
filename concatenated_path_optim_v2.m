%% Concatenated Path Optimization with Collision Detection
% This script generates collision-free unit paths by concatenating two phases:
% Phase 1: Start -> Intermediate
% Phase 2: Intermediate -> Goal
%
% Features:
% - Collision detection for robot-robot and boundary violations
% - Only stores collision-free paths
% - Phase 2 starts with exact position and theta from Phase 1
% - Configurable robot dynamics (coupled vs decoupled rotation)

clear; clc; close all;

%% Parameters
numRobots = 6;
envMin = -2;            % Environment min boundary
envMax = 13;            % Environment max boundary
configMin = 2;          % Min for random configs
configMax = 9;          % Max for random configs
K1 = 40;                % Number of primitive steps for phase 1
K2 = 40;                % Number of primitive steps for phase 2
numUnitPaths = 1;      % Number of unit paths to generate
numSeqTrials = 5;       % Number of sequence trials per path
robot_radius = 0.2;     % Robot radius for collision detection
use_coupled_dynamics = false;  % true: all robots rotate together, false: only active robots rotate

%% Storage for collision-free paths
collision_free_paths = [];
path_counter = 0;

%% Timing counters
time_phase1_optim = 0;
time_phase1_simulate = 0;
time_phase1_collision = 0;
time_phase2_optim = 0;
time_phase2_simulate = 0;
time_phase2_collision = 0;

total_start_time = tic;

for pathIdx = 1:numUnitPaths
    fprintf('\n========================================\n');
    fprintf('========== Unit Path %d/%d ==========\n', pathIdx, numUnitPaths);
    fprintf('========================================\n');
    
    %% Generate start, intermediate, and goal configurations in safe range
    P0 = configMin + rand(2, numRobots) * (configMax - configMin);  % Start
    Pf = configMin + rand(2, numRobots) * (configMax - configMin);  % Goal
    
    % Intermediate: between start and goal with noise
    alpha = 0.5;  % Random weight 0.4-0.6
    Pm = P0 + alpha * (Pf - P0) + (rand(2, numRobots) - 0.5) * 1.5;
    Pm = max(configMin, min(configMax, Pm));  % Clamp to safe range
    
    % Random orientations
    th0 = (rand(numRobots, 1) - 0.5) * 2 * pi;   % Start angles
    
    fprintf('Start P0: [%.2f,%.2f] to [%.2f,%.2f]\n', min(P0(1,:)), min(P0(2,:)), max(P0(1,:)), max(P0(2,:)));
    fprintf('Goal Pf:  [%.2f,%.2f] to [%.2f,%.2f]\n', min(Pf(1,:)), min(Pf(2,:)), max(Pf(1,:)), max(Pf(2,:)));
    
    %% Try multiple sequences for this configuration
    for seqTrial = 1:numSeqTrials
        fprintf('\n--- Trial %d/%d ---\n', seqTrial, numSeqTrials);
        
        %% Phase 1: Start -> Intermediate
        fprintf('Phase 1: Optimizing...\n');
        
        % Randomize sequence for phase 1
        rand_index1 = randi([1, 12], K1, 1);
        
        % Randomize initial guess
        u0_input1 = rand(K1, 1) * 0.5;
        w0_input1 = (rand(3*K1, 1) - 0.5) * pi;
        
        try
            % Time: Phase 1 Optimization
            t_start = tic;
            u_opt1 = fmincon_helper(P0, th0, Pm, K1, rand_index1, u0_input1, w0_input1, use_coupled_dynamics);
            time_phase1_optim = time_phase1_optim + toc(t_start);
            
            % Time: Phase 1 Simulation
            t_start = tic;
            [pos_traj1, theta_traj1] = simulate_full_trajectory(P0, th0, u_opt1, K1, rand_index1, use_coupled_dynamics);
            time_phase1_simulate = time_phase1_simulate + toc(t_start);
            
            % Time: Phase 1 Collision Check
            t_start = tic;
            [collision_detected, collision_info] = check_collision(pos_traj1, envMin, envMax, robot_radius);
            time_phase1_collision = time_phase1_collision + toc(t_start);
            
            if collision_detected
                fprintf('  Phase 1: COLLISION detected!\n');
                print_collision_details(collision_info, 1);
                continue;  % Skip to next trial
            end
            
            fprintf('  Phase 1: Collision-free!\n');
            
            % Extract final state from Phase 1
            Pm_actual = pos_traj1(1:12, K1+1);  % Final position
            thm_actual = theta_traj1(:, K1+1);   % Final theta
            
            Pm_actual_2x6 = zeros(2, numRobots);
            Pm_actual_2x6(1, :) = Pm_actual(1:2:end)';
            Pm_actual_2x6(2, :) = Pm_actual(2:2:end)';
            
        catch ME
            fprintf('  Phase 1: Optimization failed - %s\n', ME.message);
            continue;
        end
        
        %% Phase 2: Intermediate -> Goal (retry until collision-free)
        fprintf('Phase 2: Optimizing...\n');
        phase2_success = false;
        phase2_attempts = 0;
        max_phase2_attempts = 10;
        
        while ~phase2_success && phase2_attempts < max_phase2_attempts
            phase2_attempts = phase2_attempts + 1;
            
            % Randomize sequence for phase 2
            rand_index2 = randi([1, 12], K2, 1);
            
            % Randomize initial guess
            u0_input2 = rand(K2, 1) * 0.5;
            w0_input2 = (rand(3*K2, 1) - 0.5) * pi;
            
            try
                % Time: Phase 2 Optimization
                t_start = tic;
                u_opt2 = fmincon_helper(Pm_actual_2x6, thm_actual, Pf, K2, rand_index2, u0_input2, w0_input2, use_coupled_dynamics);
                time_phase2_optim = time_phase2_optim + toc(t_start);
                
                % Time: Phase 2 Simulation
                t_start = tic;
                [pos_traj2, theta_traj2] = simulate_full_trajectory(Pm_actual_2x6, thm_actual, u_opt2, K2, rand_index2, use_coupled_dynamics);
                time_phase2_simulate = time_phase2_simulate + toc(t_start);
                
                % Time: Phase 2 Collision Check
                t_start = tic;
                [collision_detected, collision_info] = check_collision(pos_traj2, envMin, envMax, robot_radius);
                time_phase2_collision = time_phase2_collision + toc(t_start);
                
                if collision_detected
                    fprintf('  Phase 2 attempt %d: COLLISION detected!\n', phase2_attempts);
                    print_collision_details(collision_info, 2);
                    continue;  % Retry Phase 2
                end
                
                fprintf('  Phase 2 attempt %d: Collision-free!\n', phase2_attempts);
                phase2_success = true;
                
            catch ME
                fprintf('  Phase 2 attempt %d: Optimization failed - %s\n', phase2_attempts, ME.message);
            end
        end
        
        if ~phase2_success
            fprintf('  Phase 2: Failed to find collision-free path after %d attempts.\n', max_phase2_attempts);
            continue;
        end
        
        %% Store collision-free path
        path_counter = path_counter + 1;
        
        path.path_id = path_counter;
        path.config_id = pathIdx;
        path.trial_id = seqTrial;
        
        % Configurations
        path.P0 = P0;
        path.Pm = Pm_actual_2x6;
        path.Pf = Pf;
        path.th0 = th0;
        path.thm = thm_actual;
        path.thf = theta_traj2(:, end);
        
        % Phase 1 state and action
        path.phase1.positions = pos_traj1;  % 12 x (K1+1)
        path.phase1.thetas = theta_traj1;   % 6 x (K1+1)
        path.phase1.switch_seq = rand_index1;
        path.phase1.u_linear = u_opt1(1:K1);
        path.phase1.u_angular = reshape(u_opt1(K1+1:end), 3, K1)';  % K1 x 3
        
        % Phase 2 state and action
        path.phase2.positions = pos_traj2;  % 12 x (K2+1)
        path.phase2.thetas = theta_traj2;   % 6 x (K2+1)
        path.phase2.switch_seq = rand_index2;
        path.phase2.u_linear = u_opt2(1:K2);
        path.phase2.u_angular = reshape(u_opt2(K2+1:end), 3, K2)';  % K2 x 3
        
        collision_free_paths = [collision_free_paths; path];
        
        fprintf('  *** Path %d saved (Config %d, Trial %d) ***\n', path_counter, pathIdx, seqTrial);
    end
end

total_elapsed_time = toc(total_start_time);

%% Summary
fprintf('\n\n========================================\n');
fprintf('========== Summary ==========\n');
fprintf('========================================\n');
fprintf('Total collision-free paths: %d\n', length(collision_free_paths));
fprintf('Success rate: %.1f%%\n', 100 * length(collision_free_paths) / (numUnitPaths * numSeqTrials));

fprintf('\n========== Timing Breakdown ==========\n');
fprintf('Total elapsed time: %.2f seconds\n', total_elapsed_time);
fprintf('\nPhase 1:\n');
fprintf('  Optimization:      %.2f s (%.1f%%)\n', time_phase1_optim, 100*time_phase1_optim/total_elapsed_time);
fprintf('  Simulation:        %.2f s (%.1f%%)\n', time_phase1_simulate, 100*time_phase1_simulate/total_elapsed_time);
fprintf('  Collision check:   %.2f s (%.1f%%)\n', time_phase1_collision, 100*time_phase1_collision/total_elapsed_time);
fprintf('  Phase 1 subtotal:  %.2f s (%.1f%%)\n', time_phase1_optim+time_phase1_simulate+time_phase1_collision, ...
    100*(time_phase1_optim+time_phase1_simulate+time_phase1_collision)/total_elapsed_time);

fprintf('\nPhase 2:\n');
fprintf('  Optimization:      %.2f s (%.1f%%)\n', time_phase2_optim, 100*time_phase2_optim/total_elapsed_time);
fprintf('  Simulation:        %.2f s (%.1f%%)\n', time_phase2_simulate, 100*time_phase2_simulate/total_elapsed_time);
fprintf('  Collision check:   %.2f s (%.1f%%)\n', time_phase2_collision, 100*time_phase2_collision/total_elapsed_time);
fprintf('  Phase 2 subtotal:  %.2f s (%.1f%%)\n', time_phase2_optim+time_phase2_simulate+time_phase2_collision, ...
    100*(time_phase2_optim+time_phase2_simulate+time_phase2_collision)/total_elapsed_time);

fprintf('\nOther overhead:      %.2f s (%.1f%%)\n', ...
    total_elapsed_time - (time_phase1_optim+time_phase1_simulate+time_phase1_collision+time_phase2_optim+time_phase2_simulate+time_phase2_collision), ...
    100 - 100*(time_phase1_optim+time_phase1_simulate+time_phase1_collision+time_phase2_optim+time_phase2_simulate+time_phase2_collision)/total_elapsed_time);

%% Save results
timestamp = datestr(now, 'yyyymmdd_HHMMSS');
filename = sprintf('collision_free_paths_%s.mat', timestamp);
save(filename, 'collision_free_paths', 'K1', 'K2', 'numRobots', ...
    'envMin', 'envMax', 'robot_radius', 'use_coupled_dynamics');
fprintf('\n%d collision-free paths saved to %s\n', length(collision_free_paths), filename);

%% ===================== Helper Functions =====================

function print_collision_details(info, phase)
    % Print detailed information about collision
    fprintf('    Collision Type: %s\n', info.type);
    fprintf('    Step: %d\n', info.step);
    
    if strcmp(info.type, 'boundary')
        fprintf('    Robot %d violated boundary: pos = (%.3f, %.3f)\n', ...
            info.robot, info.position(1), info.position(2));
        fprintf('    Allowed range: [%.1f, %.1f]\n', info.envMin, info.envMax);
        
    elseif strcmp(info.type, 'robot-robot')
        fprintf('    Robots %d and %d collided\n', info.robot1, info.robot2);
        fprintf('    Robot %d pos: (%.3f, %.3f)\n', info.robot1, info.pos1(1), info.pos1(2));
        fprintf('    Robot %d pos: (%.3f, %.3f)\n', info.robot2, info.pos2(1), info.pos2(2));
        fprintf('    Distance: %.4f (min allowed: %.4f)\n', info.distance, info.min_distance);
        
    elseif strcmp(info.type, 'segment')
        fprintf('    Robots %d and %d paths intersected\n', info.robot1, info.robot2);
        fprintf('    Between steps %d and %d\n', info.step, info.step+1);
        fprintf('    Robot %d: (%.3f,%.3f) -> (%.3f,%.3f)\n', ...
            info.robot1, info.seg1_start(1), info.seg1_start(2), info.seg1_end(1), info.seg1_end(2));
        fprintf('    Robot %d: (%.3f,%.3f) -> (%.3f,%.3f)\n', ...
            info.robot2, info.seg2_start(1), info.seg2_start(2), info.seg2_end(1), info.seg2_end(2));
        fprintf('    Min distance: %.4f (min allowed: %.4f)\n', info.distance, info.min_distance);
    end
end

function [collision, collision_info] = check_collision(pos_trajectory, envMin, envMax, robot_radius)
    % Check for collisions in trajectory
    % pos_trajectory: 12 x (K+1) matrix
    
    collision = false;
    K = size(pos_trajectory, 2) - 1;
    
    for step = 1:K+1
        % Extract positions at this step
        pos = pos_trajectory(:, step);
        
        % Check boundary violations
        for rob = 1:6
            x = pos(2*rob-1);
            y = pos(2*rob);
            
            if x < envMin || x > envMax || y < envMin || y > envMax
                collision = true;
                return;
            end
        end
        
        % Check robot-robot collisions
        for rob1 = 1:5
            x1 = pos(2*rob1-1);
            y1 = pos(2*rob1);
            
            for rob2 = rob1+1:6
                x2 = pos(2*rob2-1);
                y2 = pos(2*rob2);
                
                dist = sqrt((x2-x1)^2 + (y2-y1)^2);
                if dist < 2 * robot_radius
                    collision = true;
                    return;
                end
            end
        end
    end
    
    % Also check line segment intersections between consecutive steps
    for step = 1:K
        pos_curr = pos_trajectory(:, step);
        pos_next = pos_trajectory(:, step+1);
        
        for rob1 = 1:5
            x1_curr = pos_curr(2*rob1-1);
            y1_curr = pos_curr(2*rob1);
            x1_next = pos_next(2*rob1-1);
            y1_next = pos_next(2*rob1);
            
            for rob2 = rob1+1:6
                x2_curr = pos_curr(2*rob2-1);
                y2_curr = pos_curr(2*rob2);
                x2_next = pos_next(2*rob2-1);
                y2_next = pos_next(2*rob2);
                
                % Check if line segments intersect
                if segments_intersect(x1_curr, y1_curr, x1_next, y1_next, ...
                                     x2_curr, y2_curr, x2_next, y2_next, robot_radius)
                    collision = true;
                    return;
                end
            end
        end
    end
end

function [intersect, min_dist] = segments_intersect(x1a, y1a, x1b, y1b, x2a, y2a, x2b, y2b, radius)
    % Check if two line segments come within 2*radius of each other
    % Uses minimum distance between two line segments
    % Returns: intersect (boolean), min_dist (actual distance)
    
    % Compute closest distance between two line segments
    min_dist = min_distance_between_segments(x1a, y1a, x1b, y1b, x2a, y2a, x2b, y2b);
    
    intersect = (min_dist < 2 * radius);
end

function min_dist = min_distance_between_segments(x1a, y1a, x1b, y1b, x2a, y2a, x2b, y2b)
    % Minimum distance between two line segments in 2D
    
    % Direction vectors
    d1 = [x1b - x1a; y1b - y1a];
    d2 = [x2b - x2a; y2b - y2a];
    r = [x1a - x2a; y1a - y2a];
    
    a = dot(d1, d1);
    e = dot(d2, d2);
    f = dot(d2, r);
    
    if a <= eps && e <= eps
        % Both segments are points
        min_dist = norm(r);
        return;
    end
    
    if a <= eps
        % First segment is a point
        s = 0;
        t = max(0, min(1, f / e));
    elseif e <= eps
        % Second segment is a point
        t = 0;
        s = max(0, min(1, -dot(d1, r) / a));
    else
        % General case
        b = dot(d1, d2);
        c = dot(d1, r);
        denom = a * e - b * b;
        
        if abs(denom) < eps
            % Parallel segments
            s = 0;
            t = max(0, min(1, f / e));
        else
            s = max(0, min(1, (b * f - c * e) / denom));
            t = max(0, min(1, (b * s + f) / e));
        end
    end
    
    % Compute closest points
    c1 = [x1a; y1a] + s * d1;
    c2 = [x2a; y2a] + t * d2;
    
    min_dist = norm(c1 - c2);
end

function [pos_trajectory, theta_trajectory] = simulate_full_trajectory(P0, th0, u_opt, K, rand_index, use_coupled_dynamics)
    % Simulate full trajectory and return position and orientation at each step
    
    theta = th0(:);
    pos = zeros(12, 1);
    pos(1:2:end) = P0(1, :);
    pos(2:2:end) = P0(2, :);
    
    % Storage
    pos_trajectory = zeros(12, K+1);
    theta_trajectory = zeros(6, K+1);
    pos_trajectory(:, 1) = pos;
    theta_trajectory(:, 1) = theta;
    
    u_linear = u_opt(1:K);
    
    for i = 1:K
        dtheta_input = u_opt((3*(i-1)+1+K):(3*i+K));
        g = rand_index(i);
        
        % Apply rotation based on dynamics mode
        theta = theta + f_dtheta(g, dtheta_input, use_coupled_dynamics);
        
        % Apply linear motion
        pos = pos + f_dx(g, theta) * u_linear(i);
        
        pos_trajectory(:, i+1) = pos;
        theta_trajectory(:, i+1) = theta;
    end
end

function dtheta = f_dtheta(g, dtheta_input, use_coupled_dynamics)
    % Compute rotation delta for all 6 robots
    % If use_coupled_dynamics = true: all robots rotate together (use pinv)
    % If use_coupled_dynamics = false: only active robots in group g rotate
    
    if use_coupled_dynamics
        % Original coupled dynamics: all robots rotate together
        A_full = [1 1 0 1; 1 0 1 1; 1 0 0 1; 0 1 1 1; 0 1 0 1; 0 0 1 1];
        robot_idxs = find_robot_idxs(g);
        num_active = length(robot_idxs);
        
        A_sub = A_full(robot_idxs, :);
        u_rot = pinv(A_sub) * dtheta_input(1:num_active);
        dtheta = A_full * u_rot;  % All 6 robots rotate
    else
        % Decoupled dynamics: only active robots rotate
        robot_idxs = find_robot_idxs(g);
        num_active = length(robot_idxs);
        
        dtheta = zeros(6, 1);
        dtheta(robot_idxs) = dtheta_input(1:num_active);  % Only active robots rotate
    end
end

function robot_idxs = find_robot_idxs(s)
    switch s
        case 1
            robot_idxs = [4, 5, 6];
        case 2
            robot_idxs = [2, 3, 6];
        case 3
            robot_idxs = [1, 3, 5];
        case 4
            robot_idxs = [4, 5];
        case 5
            robot_idxs = [2, 6];
        case 6
            robot_idxs = [1, 3];
        case 7
            robot_idxs = [4];
        case 8
            robot_idxs = [2];
        case 9
            robot_idxs = [1];
        case 10
            robot_idxs = [4, 6];
        case 11
            robot_idxs = [2, 3];
        case 12
            robot_idxs = [1, 5];
        otherwise
            robot_idxs = [];
    end
end

function dx = f_dx(s, theta)
    switch s
        case 1
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));cos(theta(5));sin(theta(5));cos(theta(6));sin(theta(6))];
        case 2
            dx = [0;0;cos(theta(2));sin(theta(2));cos(theta(3));sin(theta(3));0;0;0;0;cos(theta(6));sin(theta(6))];
        case 3
            dx = [cos(theta(1));sin(theta(1));0;0;cos(theta(3));sin(theta(3));0;0;cos(theta(5));sin(theta(5));0;0];
        case 4
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));cos(theta(5));sin(theta(5));0;0];
        case 5
            dx = [0;0;cos(theta(2));sin(theta(2));0;0;0;0;0;0;cos(theta(6));sin(theta(6))];
        case 6
            dx = [cos(theta(1));sin(theta(1));0;0;cos(theta(3));sin(theta(3));0;0;0;0;0;0];
        case 7
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));0;0;0;0];
        case 8
            dx = [0;0;cos(theta(2));sin(theta(2));0;0;0;0;0;0;0;0];
        case 9
            dx = [cos(theta(1));sin(theta(1));0;0;0;0;0;0;0;0;0;0];
        case 10
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));0;0;cos(theta(6));sin(theta(6))];
        case 11
            dx = [0;0;cos(theta(2));sin(theta(2));cos(theta(3));sin(theta(3));0;0;0;0;0;0];
        case 12
            dx = [cos(theta(1));sin(theta(1));0;0;0;0;0;0;cos(theta(5));sin(theta(5));0;0];
        otherwise
            dx = zeros(12, 1);
    end
end
