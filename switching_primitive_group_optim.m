%% Switching Primitive Group Optimization Test
% This script tests the fmincon_helper function with randomized inputs
% for 6 coupled robots in a 12x12 environment.


%% Parameters
numRobots = 6;
envSize = 12;           % Environment size [0, 12] x [0, 12]
K = 80;                 % Number of primitive steps
numTestCases = 1;    % Number of test cases to run

%% Storage for results
results = struct();

for testCase = 1:numTestCases
    fprintf('\n========== Test Case %d ==========\n', testCase);
    
    %% Randomize start and goal positions for 6 robots
    % P0, Pf are 2 x 6 matrices (row 1 = x, row 2 = y)
    P0 = rand(2, numRobots) * envSize;  % Random start positions in [0, 12]
    Pf = rand(2, numRobots) * envSize;  % Random goal positions in [0, 12]
    
    %% Randomize start orientations for 6 robots
    th0 = (rand(numRobots, 1) - 0.5) * 2 * pi;  % Random angles in [-pi, pi]
    
    %% Randomize the sequence of primitive groups (1-12)
    % Group remains the same for every 1 steps, then randomizes
    switch_interval = 1; % Number of steps before switching group
    num_blocks = ceil(K / switch_interval);  
    rand_index = zeros(K, 1);
    for block = 1:num_blocks
        block_start = (block - 1) * switch_interval + 1;
        block_end = min(block * switch_interval, K);
        % Assign the same random group to all steps in this block
        rand_index(block_start:block_end) = randi([1, 12]);
    end
    
    %% Randomize initial guesses
    u0_input = rand(K, 1) * 0.5;           % Linear inputs in [0, 0.5]
    w0_input = (rand(3*K, 1) - 0.5) * pi;  % Angular inputs in [-pi/2, pi/2]
    
    %% Display test configuration
    fprintf('Start positions P0:\n');
    disp(P0);
    fprintf('Goal positions Pf:\n');
    disp(Pf);
    fprintf('Start orientations th0: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n', th0);
    fprintf('Primitive sequence (rand_index): [%s]\n', num2str(rand_index'));
    
    %% Run optimization
    try
        tic;
        u_opt = fmincon_helper(P0, th0, Pf, K, rand_index, u0_input, w0_input);
        elapsed_time = toc;
        
        %% Extract results
        u_linear = u_opt(1:K);
        u_angular = reshape(u_opt(K+1:end), 3, K)';  % K x 3 matrix
        
        %% Verify final position (simulate trajectory)
        theta = th0(:);
        pos = zeros(12, 1);
        pos(1:2:end) = P0(1, :);
        pos(2:2:end) = P0(2, :);
        
        for i = 1:K
            % Get angular input for this step
            dtheta_input = u_opt((3*(i-1)+1+K):(3*i+K));
            robot_idxs = find_robot_idxs(rand_index(i));
            num_active = length(robot_idxs);
            
            % Apply rotation
            [theta_delta, ~] = rotate_robot_helper(robot_idxs, dtheta_input(1:num_active), 2);
            theta = theta + theta_delta;
            
            % Apply linear motion
            pos = pos + f_dx(rand_index(i), theta) * u_linear(i);
        end
        
        % Compute final position error
        xf_desired = zeros(12, 1);
        xf_desired(1:2:end) = Pf(1, :);
        xf_desired(2:2:end) = Pf(2, :);
        position_error = norm(pos - xf_desired);
        
        %% Display results
        fprintf('\n--- Optimization Results ---\n');
        fprintf('Elapsed time: %.2f seconds\n', elapsed_time);
        fprintf('Final position error: %.6f\n', position_error);
        fprintf('Total linear input: %.4f\n', sum(abs(u_linear)));
        fprintf('Total angular input: %.4f\n', sum(abs(u_angular(:))));
        
        %% Store results
        results(testCase).P0 = P0;
        results(testCase).Pf = Pf;
        results(testCase).th0 = th0;
        results(testCase).rand_index = rand_index;
        results(testCase).u_opt = u_opt;
        results(testCase).position_error = position_error;
        results(testCase).elapsed_time = elapsed_time;
        results(testCase).success = (position_error < 0.01);
        
    catch ME
        fprintf('Optimization failed: %s\n', ME.message);
        results(testCase).success = false;
        results(testCase).error_message = ME.message;
    end
end

%% Summary
fprintf('\n\n========== Summary ==========\n');
for i = 1:numTestCases
    if isfield(results(i), 'position_error')
        fprintf('Test %d: Error = %.6f, Time = %.2f s, Success = %d\n', ...
            i, results(i).position_error, results(i).elapsed_time, results(i).success);
    else
        fprintf('Test %d: FAILED - %s\n', i, results(i).error_message);
    end
end

%% Save results
save('optimization_results_min_uw.mat', 'results');
fprintf('\nResults saved to optimization_results_min_uw.mat\n');

%% ===================== Local Helper Functions =====================
% These are copies of the helper functions for verification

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
