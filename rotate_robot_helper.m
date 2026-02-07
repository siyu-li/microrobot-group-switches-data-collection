function [rotations_approx, u] = rotate_robot_helper(robot_indices, rotations, phase, A_full)
% ROTATE_ROBOT_HELPER Computes control inputs to achieve desired rotations for specified robots
%
% Inputs:
%   robot_indices - Vector of robot indices to rotate (1 to 6), at most 3 robots
%   rotations     - Vector of desired rotation angles for each robot in robot_indices
%   phase         - Solver method: 1 = linprog (sparse solution), 2 = pinv (minimum norm)
%   A_full        - (Optional) 6x4 matrix encoding which group rotations affect which robot
%                   If not provided, uses default coupling matrix
%
% Outputs:
%   rotations_approx - 6x1 vector of actual rotations achieved for all robots
%   u                - 4x1 vector of control inputs [h1; h2; h3; h4]
%
% The coupling matrix A_full encodes:
%   Robot 1: affected by h1, h2, h4      -> [1 1 0 1]
%   Robot 2: affected by h1, h3, h4      -> [1 0 1 1]
%   Robot 3: affected by h1, h4          -> [1 0 0 1]
%   Robot 4: affected by h2, h3, h4      -> [0 1 1 1]
%   Robot 5: affected by h2, h4          -> [0 1 0 1]
%   Robot 6: affected by h3, h4          -> [0 0 1 1]
%
% Example:
%   % Rotate robot 5 by pi using linprog (phase 1)
%   [rot_all, u] = rotate_robot_helper(5, pi, 1);
%
%   % Rotate robots 1 and 3 by pi/2 and -pi/4 using pinv (phase 2)
%   [rot_all, u] = rotate_robot_helper([1, 3], [pi/2, -pi/4], 2);

    % Default coupling matrix if not provided
    if nargin < 4 || isempty(A_full)
        A_full = [1 1 0 1;   % Robot 1: h1 + h2 + h4
                  1 0 1 1;   % Robot 2: h1 + h3 + h4
                  1 0 0 1;   % Robot 3: h1 + h4
                  0 1 1 1;   % Robot 4: h2 + h3 + h4
                  0 1 0 1;   % Robot 5: h2 + h4
                  0 0 1 1];  % Robot 6: h3 + h4
    end
    
    % Default phase if not provided
    if nargin < 3 || isempty(phase)
        phase = 1;  % Default to linprog
    end
    
    % Input validation
    robot_indices = robot_indices(:);  % Ensure column vector
    rotations = rotations(:);          % Ensure column vector
    
    if length(robot_indices) > 3
        warning('More than 3 robots specified. System may not be controllable. Using first 3 robots.');
        robot_indices = robot_indices(1:3);
        rotations = rotations(1:3);
    end
    
    if length(robot_indices) ~= length(rotations)
        error('robot_indices and rotations must have the same length');
    end
    
    if any(robot_indices < 1) || any(robot_indices > 6)
        error('robot_indices must be between 1 and 6');
    end
    
    % Extract the constraint equations for specified robots
    A = A_full(robot_indices, :);
    b = rotations;
    
    % Solve based on phase selection
    if phase == 1
        % Phase 1: Use linear programming (sparse solution)
        % Objective function (zero cost just finds a feasible solution)
        f = zeros(4, 1);
        
        % Equality constraints: A * u = b
        Aeq = A;
        beq = b;
        
        % Bounds (unbounded)
        lb = -Inf * ones(4, 1);
        ub = Inf * ones(4, 1);
        
        % Solve using linprog
        options = optimoptions('linprog', 'Display', 'off');
        [u, ~, exitflag, ~] = linprog(f, [], [], Aeq, beq, lb, ub, options);
        
        if exitflag ~= 1
            warning('linprog did not find an optimal solution. exitflag = %d. Falling back to pinv.', exitflag);
            u = pinv(A) * b;
        end
    elseif phase == 2
        % Phase 2: Use pseudo-inverse (minimum norm solution)
        u = pinv(A) * b;
    else
        error('Invalid phase. Use 1 for linprog or 2 for pinv.');
    end
    
    % Compute the actual rotations for all 6 robots
    rotations_approx = A_full * u;
    
end