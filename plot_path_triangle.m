%% Load optimization results
load('optimization_results_min_uw.mat');  % Contains 'results' struct

% Select which test case to plot (1, 2, or 3)
testCase = 1;

% Extract data from results
P0 = results(testCase).P0;           % 2 x 6 start positions
Pf = results(testCase).Pf;           % 2 x 6 goal positions
th0 = results(testCase).th0;         % 6 x 1 start orientations
rand_index = results(testCase).rand_index;  % K x 1 group sequence
u_opt = results(testCase).u_opt;     % Optimized control inputs

%% Parameter setup
numRobots = 6;
K = length(rand_index);

% Extract linear and angular inputs from optimization result
u_linear = u_opt(1:K);
u_angular = reshape(u_opt(K+1:end), 3, K)';  % K x 3 matrix

%% Precompute rotation matrices (same as in fmincon_helper)
A_full = [1 1 0 1;   % Robot 1: h1 + h2 + h4
          1 0 1 1;   % Robot 2: h1 + h3 + h4
          1 0 0 1;   % Robot 3: h1 + h4
          0 1 1 1;   % Robot 4: h2 + h3 + h4
          0 1 0 1;   % Robot 5: h2 + h4
          0 0 1 1];  % Robot 6: h3 + h4

pinv_cache = cell(9, 1);
num_active_cache = zeros(9, 1);
for grp = 1:9
    robot_idxs = find_robot_idxs_local(grp);
    num_active_cache(grp) = length(robot_idxs);
    if ~isempty(robot_idxs)
        A_sub = A_full(robot_idxs, :);
        pinv_cache{grp} = pinv(A_sub);
    end
end

%% Simulate trajectory using optimized inputs
% Initialize state
theta = th0(:);  % 6 x 1
pos = zeros(12, 1);
pos(1:2:end) = P0(1, :);  % x positions
pos(2:2:end) = P0(2, :);  % y positions

% Store trajectory: each row is [x1,y1,x2,y2,...,x6,y6]
Path = pos';
Theta_Path = theta';

for i = 1:K
    % Get angular input for this step
    dtheta_input = u_angular(i, :)';
    g = rand_index(i);
    
    % Apply rotation using precomputed cache
    num_active = num_active_cache(g);
    if num_active > 0
        u_rot = pinv_cache{g} * dtheta_input(1:num_active);
        theta_delta = A_full * u_rot;
        theta = theta + theta_delta;
    end
    
    % Apply linear motion
    dx = f_dx_local(g, theta);
    pos = pos + dx * u_linear(i);
    
    % Store state
    Path = [Path; pos'];
    Theta_Path = [Theta_Path; theta'];
end

% Reshape Path to robot_states format
robot_states = Path;
steps = K;

%% Plotting the robots' paths
figure;
hold on;

% Define distinct colors for each robot
colors = lines(numRobots); % Generate colors for numRobots

% Initialize total path lengths array
totalPathLengths = zeros(1, numRobots);

% Parameters for the triangle shape
triangle_length = 0.4; % Length of the triangle from base to tip
triangle_width = 0.3;  % Width of the triangle base

% Plot each robot's path
for i = 1:numRobots
    % Calculate the starting indices for the current robot's position and orientation
    posIdx = 2 * (i - 1) + 1; % Position (x, y) index
    
    % Extract the robot's trajectory positions (x, y)
    X = robot_states(:, posIdx);
    Y = robot_states(:, posIdx + 1);
    
    % Plot the path for the current robot
    plot(X, Y, '-', 'LineWidth', 1.5, 'Color', colors(i, :), 'DisplayName', ['Robot ', num2str(i)]);
    % Plot the triangle for each state to represent the robot
    angle_to_next = [];
    for k = 1:length(X)-1
        % Define triangle vertices centered at the origin, pointing upwards
        triangle_shape = [
            0, triangle_length; % Tip of the triangle
            -triangle_width/2, 0; % Bottom left corner
            triangle_width/2, 0; % Bottom right corner
        ];
        
        % Calculate the angle towards the next point
        angle_to_next = atan2(Y(k+1) - Y(k), X(k+1) - X(k));

        % Rotate the triangle based on the direction angle
        rotation_matrix = [cos(angle_to_next - pi/2), -sin(angle_to_next - pi/2); 
                           sin(angle_to_next - pi/2), cos(angle_to_next - pi/2)];
        rotated_triangle = (rotation_matrix * triangle_shape')';

        % Translate the triangle to the robot's current position
        translated_triangle = rotated_triangle + [X(k), Y(k)];

        % Plot the triangle with matching color
        fill(translated_triangle(:,1), translated_triangle(:,2), colors(i, :), 'FaceAlpha', 0.5, 'EdgeColor', 'k');
    end
    % Plot the final state with a randomized orientation
    last_orientation = angle_to_next;

    % Rotate the triangle shape based on the random orientation
    rotation_matrix = [cos(last_orientation - pi/2), -sin(last_orientation - pi/2); 
                       sin(last_orientation - pi/2), cos(last_orientation - pi/2)];
    rotated_triangle = (rotation_matrix * triangle_shape')';

    % Translate the triangle to the robot's last position
    translated_triangle = rotated_triangle + [X(end), Y(end)];

    % Plot the triangle at the final state with matching color and randomized orientation
    fill(translated_triangle(:,1), translated_triangle(:,2), colors(i, :), 'FaceAlpha', 0.5, 'EdgeColor','k');
    plot(X(1), Y(1), 'go', 'MarkerSize', 10, 'LineWidth', 2); % Start point
    plot(X(end), Y(end), 'rx', 'MarkerSize', 10, 'LineWidth', 2); % End point (achieved)
    
    % Plot goal position as a diamond
    plot(Pf(1, i), Pf(2, i), 'd', 'MarkerSize', 12, 'LineWidth', 2, ...
        'MarkerEdgeColor', colors(i, :), 'MarkerFaceColor', 'none'); % Goal point
    
    % Calculate the total path length for the current robot
    for j = 1:(length(X) - 1)
        totalPathLengths(i) = totalPathLengths(i) + sqrt((X(j+1) - X(j))^2 + (Y(j+1) - Y(j))^2);
    end
    
    % Calculate final position error for this robot
    final_error = sqrt((X(end) - Pf(1, i))^2 + (Y(end) - Pf(2, i))^2);
    
    % Display the total path length and error for the current robot
    disp(['Robot ', num2str(i), ': Path length = ', num2str(totalPathLengths(i)), ...
          ', Final error = ', num2str(final_error)]);
end

disp(['Total path length for all Robots: ', num2str(sum(totalPathLengths))]);
disp(['Position error: ', num2str(results(testCase).position_error)]);

% Enhancements for the plot
xlabel('X Coordinate');
ylabel('Y Coordinate');
axis equal;  % Preserve aspect ratio
title(['Optimization Result - Test Case ', num2str(testCase)]);
% Adjust axis limits based on data
all_x = robot_states(:, 1:2:end);
all_y = robot_states(:, 2:2:end);
xlim([min(all_x(:))-1, max(all_x(:))+1]);
ylim([min(all_y(:))-1, max(all_y(:))+1]);
box on;
hold off;

%% Local helper functions for trajectory simulation
function robot_idxs = find_robot_idxs_local(s)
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
        otherwise
            robot_idxs = [];
    end
end

function dx = f_dx_local(s, theta)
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
        otherwise
            dx = zeros(12, 1);
    end
end