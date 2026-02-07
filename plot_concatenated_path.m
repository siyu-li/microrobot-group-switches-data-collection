%% Plot Concatenated Path
% This script visualizes a single concatenated path from the saved data
% Usage: plot_concatenated_path('all_concatenated_paths_YYYYMMDD_HHMMSS.mat', path_index)

function plot_concatenated_path(filename, path_idx)
    % Load the data
    if nargin < 1
        % If no filename provided, look for most recent file
        files = dir('all_concatenated_paths_*.mat');
        if isempty(files)
            error('No concatenated path files found!');
        end
        [~, idx] = max([files.datenum]);
        filename = files(idx).name;
        fprintf('Loading most recent file: %s\n', filename);
    end
    
    if nargin < 2
        path_idx = 1;  % Default to first path
    end
    
    data = load(filename);
    all_paths = data.all_paths;
    
    if path_idx > length(all_paths)
        error('Path index %d exceeds number of paths (%d)', path_idx, length(all_paths));
    end
    
    path = all_paths(path_idx);
    
    fprintf('\n========== Path %d Details ==========\n', path_idx);
    fprintf('Config ID: %d\n', path.config_id);
    fprintf('Phase 1: Seq=%d, Init=%d, Error=%.6f\n', ...
        path.phase1_seq, path.phase1_init, path.error_phase1);
    fprintf('Phase 2: Seq=%d, Init=%d, Error=%.6f\n', ...
        path.phase2_seq, path.phase2_init, path.error_phase2);
    fprintf('Total steps: %d (%d + %d)\n', path.K_total, path.K1, path.K2);
    
    %% Create figure
    figure('Position', [100, 100, 1400, 800]);
    
    %% Plot 1: Robot Trajectories
    subplot(2, 3, [1, 4]);
    hold on; grid on; axis equal;
    title(sprintf('Robot Trajectories (Path %d)', path_idx));
    xlabel('X Position'); ylabel('Y Position');
    
    colors = lines(6);
    
    % Extract trajectories for each robot
    for rob = 1:6
        x_traj = path.pos_trajectory(2*rob-1, :);
        y_traj = path.pos_trajectory(2*rob, :);
        
        % Plot trajectory
        plot(x_traj, y_traj, '-', 'Color', colors(rob,:), 'LineWidth', 1.5);
        
        % Mark start, intermediate, and goal
        plot(x_traj(1), y_traj(1), 'o', 'Color', colors(rob,:), ...
            'MarkerSize', 10, 'MarkerFaceColor', colors(rob,:));
        plot(x_traj(path.K1+1), y_traj(path.K1+1), 's', 'Color', colors(rob,:), ...
            'MarkerSize', 10, 'MarkerFaceColor', colors(rob,:));
        plot(x_traj(end), y_traj(end), 'p', 'Color', colors(rob,:), ...
            'MarkerSize', 12, 'MarkerFaceColor', colors(rob,:));
        
        % Add robot number at start
        text(x_traj(1), y_traj(1), sprintf(' R%d', rob), 'FontSize', 10);
    end
    
    % Add legend
    legend({'R1','R2','R3','R4','R5','R6'}, 'Location', 'best');
    
    % Mark phase transition
    plot(path.pos_trajectory(1:2:end, path.K1+1), ...
         path.pos_trajectory(2:2:end, path.K1+1), 'ks', ...
         'MarkerSize', 8, 'LineWidth', 2);
    
    hold off;
    
    %% Plot 2: Orientation vs Time
    subplot(2, 3, 2);
    hold on; grid on;
    title('Robot Orientations');
    xlabel('Time Step'); ylabel('Angle (rad)');
    
    for rob = 1:6
        plot(0:path.K_total, path.theta_trajectory(rob, :), ...
            '-', 'Color', colors(rob,:), 'LineWidth', 1.5);
    end
    
    % Mark phase transition
    xline(path.K1, 'k--', 'LineWidth', 2);
    text(path.K1, 0, ' Phase 1|2', 'FontSize', 10);
    
    legend({'R1','R2','R3','R4','R5','R6'}, 'Location', 'best');
    hold off;
    
    %% Plot 3: Control Inputs
    subplot(2, 3, 3);
    u_linear = path.u_concat(1:path.K_total);
    stem(1:path.K_total, u_linear, 'filled');
    grid on;
    title('Linear Control Inputs');
    xlabel('Time Step'); ylabel('u_{linear}');
    xline(path.K1, 'r--', 'LineWidth', 2);
    
    %% Plot 4: Group Switching Sequence
    subplot(2, 3, 5);
    stairs(1:path.K_total, path.rand_index_concat, 'LineWidth', 2);
    grid on;
    title('Primitive Group Sequence');
    xlabel('Time Step'); ylabel('Group Index');
    ylim([0, 13]);
    xline(path.K1, 'r--', 'LineWidth', 2);
    
    %% Plot 5: Angular Control Inputs
    subplot(2, 3, 6);
    u_angular = reshape(path.u_concat(path.K_total+1:end), 3, path.K_total)';
    hold on; grid on;
    plot(1:path.K_total, u_angular(:,1), 'b-', 'LineWidth', 1.5);
    plot(1:path.K_total, u_angular(:,2), 'r-', 'LineWidth', 1.5);
    plot(1:path.K_total, u_angular(:,3), 'g-', 'LineWidth', 1.5);
    xline(path.K1, 'k--', 'LineWidth', 2);
    title('Angular Control Inputs');
    xlabel('Time Step'); ylabel('\Delta\theta');
    legend({'\Delta\theta_1', '\Delta\theta_2', '\Delta\theta_3'}, 'Location', 'best');
    hold off;
    
    sgtitle(sprintf('Concatenated Path %d: Total Error = %.6f', ...
        path_idx, path.error_phase1 + path.error_phase2), 'FontSize', 14, 'FontWeight', 'bold');
end
