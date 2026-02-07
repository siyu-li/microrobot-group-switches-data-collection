%% Concatenated Path Optimization
% This script generates unit paths by concatenating two optimization phases:
% Phase 1: Start -> Intermediate
% Phase 2: Intermediate -> Goal
% 
% Key Features:
% 1. Saves ALL combinations of Phase 1 and Phase 2 paths (not just the best)
% 2. Phase 2 starts with exact theta angles from Phase 1 ending (continuity)
% 3. Multiple randomizations for both sequence and initial guesses
% 4. Stores intermediate states for future plotting

clear; clc; close all;


%% Parameters
numRobots = 6;
envSize = 8;           % Environment size [0, 8] x [0, 8]
K1 = 40;                % Number of primitive steps for phase 1
K2 = 40;                % Number of primitive steps for phase 2
numUnitPaths = 1;       % Number of unit paths to generate
numSeqTrials = 5;       % Number of different sequence randomizations per configuration
numInitTrials = 3;      % Number of different initial guess randomizations per sequence

%% Storage for results
all_paths = [];         % Store all concatenated paths
path_counter = 0;       % Counter for all paths

for pathIdx = 1:numUnitPaths
    fprintf('\n========================================\n');
    fprintf('========== Unit Path %d/%d ==========\n', pathIdx, numUnitPaths);
    fprintf('========================================\n');
    
    %% Generate start, intermediate, and goal configurations
    % Ensure intermediate and goal are not too close to start
    validConfig = false;
    while ~validConfig
        P0 = rand(2, numRobots) * envSize;  % Start positions
        Pf = rand(2, numRobots) * envSize;  % Goal positions
        
        % Intermediate position: between start and goal with some randomness
        % Not exactly midpoint to avoid being too close to either
        alpha = 0.5;  % Fixed weight
        Pm = P0 + alpha * (Pf - P0) + (rand(2, numRobots) - 0.5) * 2;  % Add some noise
        
        % Clamp intermediate to environment bounds
        Pm = max(0, min(envSize, Pm));
        
        % Check distances
        dist_start_to_mid = norm(P0(:) - Pm(:));
        dist_mid_to_goal = norm(Pm(:) - Pf(:));
        dist_start_to_goal = norm(P0(:) - Pf(:));
        
        % Ensure paths are not too short and goal is not too close to start
        if dist_start_to_mid > 3 && dist_mid_to_goal > 3 && dist_start_to_goal > 6
            validConfig = true;
        end
    end
    
    % Random orientations
    th0 = (rand(numRobots, 1) - 0.5) * 2 * pi;   % Start angles
    thm = (rand(numRobots, 1) - 0.5) * 2 * pi;   % Intermediate angles
    
    fprintf('\nConfiguration:\n');
    fprintf('  Distance P0->Pm: %.2f\n', dist_start_to_mid);
    fprintf('  Distance Pm->Pf: %.2f\n', dist_mid_to_goal);
    fprintf('  Distance P0->Pf: %.2f\n', dist_start_to_goal);
    
    %% Optimize Phase 1: Start -> Intermediate
    fprintf('\n--- Phase 1: Start -> Intermediate ---\n');
    phase1_results = [];  % Store all phase 1 results
    
    for seqTrial = 1:numSeqTrials
        % Randomize sequence for phase 1
        switch_interval = 1;
        num_blocks1 = ceil(K1 / switch_interval);
        rand_index1 = zeros(K1, 1);
        for block = 1:num_blocks1
            block_start = (block - 1) * switch_interval + 1;
            block_end = min(block * switch_interval, K1);
            rand_index1(block_start:block_end) = randi([1, 12]);
        end
        
        for initTrial = 1:numInitTrials
            % Randomize initial guess
            u0_input1 = rand(K1, 1) * 0.5;
            w0_input1 = (rand(3*K1, 1) - 0.5) * pi;
            
            try
                u_opt1 = fmincon_helper(P0, th0, Pm, K1, rand_index1, u0_input1, w0_input1);
                
                % Compute final state
                [pos_final1, theta_final1] = simulate_trajectory(P0, th0, u_opt1, K1, rand_index1);
                xm_desired = zeros(12, 1);
                xm_desired(1:2:end) = Pm(1, :);
                xm_desired(2:2:end) = Pm(2, :);
                error1 = norm(pos_final1 - xm_desired);
                
                % Store this result
                result1.u_opt = u_opt1;
                result1.rand_index = rand_index1;
                result1.pos_final = pos_final1;
                result1.theta_final = theta_final1;
                result1.error = error1;
                result1.seqTrial = seqTrial;
                result1.initTrial = initTrial;
                phase1_results = [phase1_results; result1];
                
                fprintf('  Seq %d/%d, Init %d/%d: Error = %.6f\n', ...
                    seqTrial, numSeqTrials, initTrial, numInitTrials, error1);
            catch ME
                fprintf('  Seq %d/%d, Init %d/%d: FAILED - %s\n', ...
                    seqTrial, numSeqTrials, initTrial, numInitTrials, ME.message);
            end
        end
    end
    
    if isempty(phase1_results)
        fprintf('Phase 1 optimization failed for all trials!\n');
        continue;
    end
    
    fprintf('Phase 1 completed: %d successful results\n', length(phase1_results));
    
    %% Loop through all Phase 1 results and optimize Phase 2 for each
    fprintf('\n--- Phase 2: Intermediate -> Goal (for all Phase 1 results) ---\n');
    
    for p1_idx = 1:length(phase1_results)
        result1 = phase1_results(p1_idx);
        
        % Extract intermediate state from this phase 1 result
        Pm_actual = zeros(2, numRobots);
        Pm_actual(1, :) = result1.pos_final(1:2:end)';
        Pm_actual(2, :) = result1.pos_final(2:2:end)';
        thm_actual = result1.theta_final;  % Use the exact final theta from Phase 1
        
        fprintf('\n  Processing Phase 1 result %d/%d (Seq %d, Init %d)\n', ...
            p1_idx, length(phase1_results), result1.seqTrial, result1.initTrial);
        
        for seqTrial = 1:numSeqTrials
            % Randomize sequence for phase 2
            switch_interval = 1;
            num_blocks2 = ceil(K2 / switch_interval);
            rand_index2 = zeros(K2, 1);
            for block = 1:num_blocks2
                block_start = (block - 1) * switch_interval + 1;
                block_end = min(block * switch_interval, K2);
                rand_index2(block_start:block_end) = randi([1, 12]);
            end
            
            for initTrial = 1:numInitTrials
                % Randomize initial guess
                u0_input2 = rand(K2, 1) * 0.5;
                w0_input2 = (rand(3*K2, 1) - 0.5) * pi;
                
                try
                    % Phase 2 starts with exact theta from Phase 1 ending
                    u_opt2 = fmincon_helper(Pm_actual, thm_actual, Pf, K2, rand_index2, u0_input2, w0_input2);
                    
                    % Compute final state
                    [pos_final2, theta_final2] = simulate_trajectory(Pm_actual, thm_actual, u_opt2, K2, rand_index2);
                    xf_desired = zeros(12, 1);
                    xf_desired(1:2:end) = Pf(1, :);
                    xf_desired(2:2:end) = Pf(2, :);
                    error2 = norm(pos_final2 - xf_desired);
                    
                    %% Concatenate this combination and save
                    path_counter = path_counter + 1;
                    
                    u_concat = [result1.u_opt; u_opt2];
                    rand_index_concat = [result1.rand_index; rand_index2];
                    K_total = K1 + K2;
                    
                    % Simulate full trajectory
                    [pos_trajectory, theta_trajectory] = simulate_full_trajectory(P0, th0, u_concat, K_total, rand_index_concat);
                    
                    % Store this concatenated path
                    concat_path.path_id = path_counter;
                    concat_path.config_id = pathIdx;
                    concat_path.phase1_seq = result1.seqTrial;
                    concat_path.phase1_init = result1.initTrial;
                    concat_path.phase2_seq = seqTrial;
                    concat_path.phase2_init = initTrial;
                    concat_path.P0 = P0;
                    concat_path.Pm = Pm_actual;
                    concat_path.Pf = Pf;
                    concat_path.th0 = th0;
                    concat_path.thm = thm_actual;
                    concat_path.thf = theta_final2;
                    concat_path.u_concat = u_concat;
                    concat_path.rand_index_concat = rand_index_concat;
                    concat_path.K1 = K1;
                    concat_path.K2 = K2;
                    concat_path.K_total = K_total;
                    concat_path.error_phase1 = result1.error;
                    concat_path.error_phase2 = error2;
                    concat_path.pos_trajectory = pos_trajectory;
                    concat_path.theta_trajectory = theta_trajectory;
                    
                    % Extract linear and angular inputs
                    u_linear = u_concat(1:K_total);
                    u_angular = reshape(u_concat(K_total+1:end), 3, K_total)';
                    concat_path.total_linear_input = sum(abs(u_linear));
                    concat_path.total_angular_input = sum(abs(u_angular(:)));
                    
                    all_paths = [all_paths; concat_path];
                    
                    fprintf('    Path %d saved: P2 Seq %d/%d, Init %d/%d, Error2 = %.6f\n', ...
                        path_counter, seqTrial, numSeqTrials, initTrial, numInitTrials, error2);
                catch ME
                    fprintf('    P2 Seq %d/%d, Init %d/%d: FAILED - %s\n', ...
                        seqTrial, numSeqTrials, initTrial, numInitTrials, ME.message);
                end
            end
        end
    end
end

%% Summary
fprintf('\n\n========================================\n');
fprintf('========== Summary ==========\n');
fprintf('========================================\n');
fprintf('Total concatenated paths generated: %d\n', length(all_paths));
fprintf('From %d different start/goal configurations\n', numUnitPaths);

if ~isempty(all_paths)
    % Display statistics
    errors_phase1 = [all_paths.error_phase1];
    errors_phase2 = [all_paths.error_phase2];
    
    fprintf('\nPhase 1 Errors: Min = %.6f, Max = %.6f, Mean = %.6f\n', ...
        min(errors_phase1), max(errors_phase1), mean(errors_phase1));
    fprintf('Phase 2 Errors: Min = %.6f, Max = %.6f, Mean = %.6f\n', ...
        min(errors_phase2), max(errors_phase2), mean(errors_phase2));
    
    % Show a few examples
    fprintf('\nFirst 5 paths:\n');
    for i = 1:min(5, length(all_paths))
        fprintf('  Path %d: Config %d, P1(%d,%d), P2(%d,%d), Err1=%.4f, Err2=%.4f\n', ...
            all_paths(i).path_id, all_paths(i).config_id, ...
            all_paths(i).phase1_seq, all_paths(i).phase1_init, ...
            all_paths(i).phase2_seq, all_paths(i).phase2_init, ...
            all_paths(i).error_phase1, all_paths(i).error_phase2);
    end
end

%% Save results
timestamp = datestr(now, 'yyyymmdd_HHMMSS');
filename = sprintf('all_concatenated_paths_%s.mat', timestamp);
save(filename, 'all_paths', 'K1', 'K2', 'numRobots', 'envSize');
fprintf('\nAll %d paths saved to %s\n', length(all_paths), filename);

%% ===================== Helper Functions =====================

function [pos_final, theta_final] = simulate_trajectory(P0, th0, u_opt, K, rand_index)
    % Simulate trajectory and return final position and orientation
    A_full = [1 1 0 1; 1 0 1 1; 1 0 0 1; 0 1 1 1; 0 1 0 1; 0 0 1 1];
    
    theta = th0(:);
    pos = zeros(12, 1);
    pos(1:2:end) = P0(1, :);
    pos(2:2:end) = P0(2, :);
    
    u_linear = u_opt(1:K);
    
    for i = 1:K
        dtheta_input = u_opt((3*(i-1)+1+K):(3*i+K));
        robot_idxs = find_robot_idxs(rand_index(i));
        num_active = length(robot_idxs);
        
        A_sub = A_full(robot_idxs, :);
        u_rot = pinv(A_sub) * dtheta_input(1:num_active);
        theta_delta = A_full * u_rot;
        theta = theta + theta_delta;
        
        pos = pos + f_dx(rand_index(i), theta) * u_linear(i);
    end
    
    pos_final = pos;
    theta_final = theta;
end

function [pos_trajectory, theta_trajectory] = simulate_full_trajectory(P0, th0, u_opt, K, rand_index)
    % Simulate full trajectory and return position and orientation at each step
    A_full = [1 1 0 1; 1 0 1 1; 1 0 0 1; 0 1 1 1; 0 1 0 1; 0 0 1 1];
    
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
        robot_idxs = find_robot_idxs(rand_index(i));
        num_active = length(robot_idxs);
        
        A_sub = A_full(robot_idxs, :);
        u_rot = pinv(A_sub) * dtheta_input(1:num_active);
        theta_delta = A_full * u_rot;
        theta = theta + theta_delta;
        
        pos = pos + f_dx(rand_index(i), theta) * u_linear(i);
        
        pos_trajectory(:, i+1) = pos;
        theta_trajectory(:, i+1) = theta;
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
