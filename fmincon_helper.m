function [u] = fmincon_helper(P0, th0, Pf, K, rand_index, u0_input, w0_input, use_coupled_dynamics)
% FMINCON_HELPER Solves for linear and angular inputs for a trajectory of primitive groups
%
% Inputs:
%   P0         - Initial positions (2 x 6) matrix
%   th0        - Initial angles (6 x 1) vector
%   Pf         - Final positions (2 x 6) matrix
%   K          - Number of steps/primitives
%   rand_index - (K x 1) vector of group indices (1-12) for each step
%   u0_input   - (Optional) Initial guess for linear inputs (K x 1)
%   w0_input   - (Optional) Initial guess for angular inputs (3*K x 1)
%   use_coupled_dynamics - (Optional) true: all robots rotate together (pinv)
%                                     false: only active robots rotate (default)
%
% Outputs:
%   u          - Optimized control inputs [linear (K); angular (3*K)]
%
% Decision variables: u = [u_linear(1:K); dtheta(1:3*K)]
%   - u(1:K): linear input magnitudes for each step
%   - u(K+1:4*K): angular inputs (3 per step, for up to 3 active robots)

%% fmincon setup
fun = @J;
options = optimoptions('fmincon', 'Algorithm', 'interior-point', ...
    'MaxFunctionEvaluations', 6000000, 'MaxIterations', 10000, 'Display', 'off');

% Default to decoupled dynamics if not specified
if nargin < 8 || isempty(use_coupled_dynamics)
    use_coupled_dynamics = false;
end

% Use provided u0_input if given, otherwise use zeros
if nargin < 6 || isempty(u0_input)
    u0_linear = zeros(K, 1);
else
    u0_linear = u0_input(:);  % Ensure column vector
end

if nargin < 7 || isempty(w0_input)
    w0_angular = zeros(3*K, 1);
else
    w0_angular = w0_input(:);  % Ensure column vector
end

% Combine initial guesses: [linear inputs; angular inputs]
u0 = [u0_linear; w0_angular];

%% Precompute for optimization (only if using coupled dynamics)
if use_coupled_dynamics
    % Precompute pinv matrices for rotation (for coupled dynamics)
    A_full = [1 1 0 1;   % Robot 1: h1 + h2 + h4
              1 0 1 1;   % Robot 2: h1 + h3 + h4
              1 0 0 1;   % Robot 3: h1 + h4
              0 1 1 1;   % Robot 4: h2 + h3 + h4
              0 1 0 1;   % Robot 5: h2 + h4
              0 0 1 1];  % Robot 6: h3 + h4

    % Precompute for all 12 group indices
    pinv_cache = cell(12, 1);
    num_active_cache = zeros(12, 1);

    for grp = 1:12
        robot_idxs = find_robot_idxs(grp);
        num_active_cache(grp) = length(robot_idxs);
        A_sub = A_full(robot_idxs, :);
        pinv_cache{grp} = pinv(A_sub);
    end
end

A = [];
b = [];
Aeq = [];
beq = [];

% Bounds: linear inputs [0, 1], angular inputs [-pi, pi]
lb = [zeros(K, 1); -pi * ones(3*K, 1)];
ub = [0.5*ones(K, 1);   pi * ones(3*K, 1)];

nonlcon = @reachcon;
u = fmincon(fun, u0, A, b, Aeq, beq, lb, ub, nonlcon, options);

    %% cost function (nested function has access to K)
    function y = J(u)
        % Minimize total control effort
        y = sum(u);
    end

    %% xf constraints
    function [c,ceq] = reachcon(u)

        xf = zeros(1,12);
        xf(1:2:end) = Pf(1,:);
        xf(2:2:end) = Pf(2,:);
        xf = xf';

        % Initialize theta state for all 6 robots
        theta = th0(:);  % Ensure 6x1 column vector

        x0 = zeros(1,12);
        x0(1:2:end) = P0(1,:);
        x0(2:2:end) = P0(2,:);
        ceq = x0';

        for i = 1:K
            % Get the rotation angles for this step (3 values per step)
            dtheta_input = u((3*(i-1)+1+K):(3*i+K));
            
            % Get group index for this step
            g = rand_index(i);
            
            % Apply rotation based on dynamics mode
            if use_coupled_dynamics
                % Use precomputed cache for rotation (FAST, all robots rotate)
                num_active = num_active_cache(g);
                u_rot = pinv_cache{g} * dtheta_input(1:num_active);
                theta_delta = A_full * u_rot;
                theta = theta + theta_delta;  % Update all 6 robot angles
            else
                % Decoupled dynamics: only active robots rotate
                robot_idxs = find_robot_idxs(g);
                num_active = length(robot_idxs);
                theta(robot_idxs) = theta(robot_idxs) + dtheta_input(1:num_active);
            end
            
            % Compute position change based on updated theta
            ceq = ceq + f_dx(g, theta) * u(i);
        end
        c = [];
        ceq = ceq - xf;
    end


end

%% orientations
    function robot_idxs = find_robot_idxs(s)
        % Returns the robot indices that are active (can be rotated) for each group
        % Groups 1-3: full Lie bracket primitives (3 robots each)
        % Groups 4-12: reduced primitives (fewer robots)
        switch s
            case 1
                robot_idxs = [4, 5, 6];  % f1 affects robots 4,5,6
            case 2
                robot_idxs = [2, 3, 6];  % f2 affects robots 2,3,6
            case 3
                robot_idxs = [1, 3, 5];  % f3 affects robots 1,3,5
            case 4
                robot_idxs = [4, 5];     % subset
            case 5
                robot_idxs = [2, 6];     % subset
            case 6
                robot_idxs = [1, 3];     % subset
            case 7
                robot_idxs = [4];        % single robot
            case 8
                robot_idxs = [2];        % single robot
            case 9
                robot_idxs = [1];        % single robot
            case 10
                robot_idxs = [4, 6];     % subset
            case 11
                robot_idxs = [2, 3];     % subset
            case 12
                robot_idxs = [1, 5];     % subset
        end
    end


%% positions
    function dx = f_dx(s, theta)
        if s == 1
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));cos(theta(5));sin(theta(5));cos(theta(6));sin(theta(6))];
        end
        if s == 2
            dx = [0;0;cos(theta(2));sin(theta(2));cos(theta(3));sin(theta(3));0;0;0;0;cos(theta(6));sin(theta(6));];
        end
        if s == 3
            dx = [cos(theta(1));sin(theta(1));0;0;cos(theta(3));sin(theta(3));0;0;cos(theta(5));sin(theta(5));0;0];
        end
        if s == 4
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));cos(theta(5));sin(theta(5));0;0];
        end
        if s == 5
            dx = [0;0;cos(theta(2));sin(theta(2));0;0;0;0;0;0;cos(theta(6));sin(theta(6));];
        end
        if s == 6
            dx = [cos(theta(1));sin(theta(1));0;0;cos(theta(3));sin(theta(3));0;0;0;0;0;0];
        end
        if s == 7
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));0;0;0;0];
        end
        if s == 8
            dx = [0;0;cos(theta(2));sin(theta(2));0;0;0;0;0;0;0;0;];
        end
        if s == 9
            dx = [cos(theta(1));sin(theta(1));0;0;0;0;0;0;0;0;0;0];
        end
        if s == 10
            dx = [0;0;0;0;0;0; cos(theta(4));sin(theta(4));0;0;cos(theta(6));sin(theta(6))];
        end
        if s == 11
            dx = [0;0;cos(theta(2));sin(theta(2));cos(theta(3));sin(theta(3));0;0;0;0;0;0];
        end
        if s == 12
            dx = [cos(theta(1));sin(theta(1));0;0;0;0;0;0;cos(theta(5));sin(theta(5));0;0];
        end
    end
    