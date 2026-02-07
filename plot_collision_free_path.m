%% Plot Collision-Free Concatenated Path
% This script visualizes a single concatenated path from the saved data
% Usage: plot_collision_free_path('collision_free_paths_YYYYMMDD_HHMMSS.mat', path_index)

function plot_collision_free_path(filename, path_idx)
    % Load the data
    if nargin < 1
        % If no filename provided, look for most recent file
        files = dir('collision_free_paths_*.mat');
        if isempty(files)
            error('No collision-free path files found!');
        end
        [~, idx] = max([files.datenum]);
        filename = files(idx).name;
        fprintf('Loading most recent file: %s\n', filename);
    end
    
    if nargin < 2
        path_idx = 1;  % Default to first path
    end
    
    data = load(filename);
    paths = data.collision_free_paths;
    
    if path_idx > length(paths)
        error('Path index %d exceeds number of paths (%d)', path_idx, length(paths));
    end
    
    path = paths(path_idx);
    
    fprintf('\n========== Path %d Details ==========\n', path_idx);
    fprintf('Config ID: %d, Trial ID: %d\n', path.config_id, path.trial_id);
    fprintf('Phase 1: %d steps\n', length(path.phase1.u_linear));
    fprintf('Phase 2: %d steps\n', length(path.phase2.u_linear));
    
    %% Create figure
    figure('Position', [100, 100, 1600, 900]);
    
    % Combine trajectories
    K1 = length(path.phase1.u_linear);
    K2 = length(path.phase2.u_linear);
    
    % Phase 1: columns 1 to K1+1
    % Phase 2: columns 1 to K2+1, but we skip first column (duplicate of phase1 end)
    pos_full = [path.phase1.positions, path.phase2.positions(:, 2:end)];
    theta_full = [path.phase1.thetas, path.phase2.thetas(:, 2:end)];
    
    %% Plot 1: Robot Trajectories
    subplot(2, 3, [1, 4]);
    hold on; grid on; axis equal;
    title(sprintf('Robot Trajectories (Path %d)', path_idx), 'FontSize', 12, 'FontWeight', 'bold');
    xlabel('X Position'); ylabel('Y Position');
    
    % Draw environment boundaries
    if isfield(data, 'envMin') && isfield(data, 'envMax')
        rectangle('Position', [data.envMin, data.envMin, ...
                  data.envMax-data.envMin, data.envMax-data.envMin], ...
                  'EdgeColor', 'k', 'LineWidth', 2, 'LineStyle', '--');
    end
    
    colors = lines(6);
    
    % Extract trajectories for each robot
    for rob = 1:6
        x_traj = pos_full(2*rob-1, :);
        y_traj = pos_full(2*rob, :);
        
        % Plot trajectory
        plot(x_traj, y_traj, '-', 'Color', colors(rob,:), 'LineWidth', 2);
        
        % Mark start (circle), intermediate (square), and goal (pentagram)
        plot(x_traj(1), y_traj(1), 'o', 'Color', colors(rob,:), ...
            'MarkerSize', 12, 'MarkerFaceColor', colors(rob,:));
        plot(x_traj(K1+1), y_traj(K1+1), 's', 'Color', colors(rob,:), ...
            'MarkerSize', 12, 'MarkerFaceColor', colors(rob,:));
        plot(x_traj(end), y_traj(end), 'p', 'Color', colors(rob,:), ...
            'MarkerSize', 14, 'MarkerFaceColor', colors(rob,:));
        
        % Add robot number at start
        text(x_traj(1)-0.3, y_traj(1), sprintf('R%d', rob), 'FontSize', 11, 'FontWeight', 'bold');
    end
    
    legend({'Boundary','R1','R2','R3','R4','R5','R6'}, 'Location', 'best');
    hold off;
    
    %% Plot 2: Orientation vs Time
    subplot(2, 3, 2);
    hold on; grid on;
    title('Robot Orientations', 'FontSize', 12, 'FontWeight', 'bold');
    xlabel('Time Step'); ylabel('Angle (rad)');
    
    total_steps = size(theta_full, 2) - 1;
    for rob = 1:6
        plot(0:total_steps, theta_full(rob, :), '-', 'Color', colors(rob,:), 'LineWidth', 1.5);
    end
    
    % Mark phase transition
    xline(K1, 'k--', 'LineWidth', 2);
    text(K1, min(theta_full(:)), ' Phase 1|2', 'FontSize', 10, 'FontWeight', 'bold');
    
    legend({'R1','R2','R3','R4','R5','R6'}, 'Location', 'best');
    hold off;
    
    %% Plot 3: Linear Control Inputs
    subplot(2, 3, 3);
    u_linear_full = [path.phase1.u_linear; path.phase2.u_linear];
    stem(1:length(u_linear_full), u_linear_full, 'filled', 'LineWidth', 1.5);
    grid on;
    title('Linear Control Inputs', 'FontSize', 12, 'FontWeight', 'bold');
    xlabel('Time Step'); ylabel('u_{linear}');
    xline(K1, 'r--', 'LineWidth', 2);
    
    %% Plot 4: Group Switching Sequence
    subplot(2, 3, 5);
    switch_seq_full = [path.phase1.switch_seq; path.phase2.switch_seq];
    stairs(1:length(switch_seq_full), switch_seq_full, 'LineWidth', 2);
    grid on;
    title('Primitive Group Sequence', 'FontSize', 12, 'FontWeight', 'bold');
    xlabel('Time Step'); ylabel('Group Index');
    ylim([0, 13]);
    yticks(1:12);
    xline(K1, 'r--', 'LineWidth', 2);
    
    %% Plot 5: Angular Control Inputs
    subplot(2, 3, 6);
    u_angular_full = [path.phase1.u_angular; path.phase2.u_angular];
    hold on; grid on;
    plot(1:size(u_angular_full, 1), u_angular_full(:,1), 'b-', 'LineWidth', 1.5);
    plot(1:size(u_angular_full, 1), u_angular_full(:,2), 'r-', 'LineWidth', 1.5);
    plot(1:size(u_angular_full, 1), u_angular_full(:,3), 'g-', 'LineWidth', 1.5);
    xline(K1, 'k--', 'LineWidth', 2);
    title('Angular Control Inputs', 'FontSize', 12, 'FontWeight', 'bold');
    xlabel('Time Step'); ylabel('\Delta\theta (rad)');
    legend({'\Delta\theta_1', '\Delta\theta_2', '\Delta\theta_3'}, 'Location', 'best');
    hold off;
    
    sgtitle(sprintf('Collision-Free Path %d (Config %d, Trial %d)', ...
        path_idx, path.config_id, path.trial_id), 'FontSize', 14, 'FontWeight', 'bold');
end
