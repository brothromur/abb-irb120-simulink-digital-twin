%% Task B: Workspace Analysis (Reachable, Dexterous, Visualization)
% Run this to generate the final overlay plot for your report.

% Initialization
num_samples = 20000; % High density for a good-looking report cloud
reachable_points = zeros(3, num_samples);
dexterous_points = zeros(3, num_samples);
dex_count = 0;

% Load robot if not already in workspace
if ~exist('DOF6_Arm', 'var')
    DOF6_Arm = importrobot('abbIrb120.urdf');
    DOF6_Arm.DataFormat = 'column'; % Required for Jacobian calculations
end

% 2. Reachable & Dexterous Calculation Loop
for i = 1:num_samples
    % Generate a random valid joint configuration
    q_rand = randomConfiguration    (DOF6_Arm);
    
    % A. Reachable Workspace: Get the XYZ position of tool0
    T = getTransform(DOF6_Arm, q_rand, 'tool0');
    pos = T(1:3, 4);
    reachable_points(:, i) = pos;
    
    % B. Dexterous Workspace: Calculate Yoshikawa Manipulability
    % We extract the Jacobian to see how freely the arm can move here
    J = geometricJacobian(DOF6_Arm, q_rand, 'tool0');
    w = sqrt(det(J * J')); 
    
    % If w > 0.015, the IRB 120 has excellent multi-directional freedom.
    % We classify these specific points as the "Dexterous" zone.
    if w > 0.015
        dex_count = dex_count + 1;
        dexterous_points(:, dex_count) = pos;
    end
end

% Clean up the pre-allocated array
dexterous_points = dexterous_points(:, 1:dex_count);
disp(['Calculation complete. Found ', num2str(dex_count), ' highly dexterous points.']);

%% 3. Visualization
figure('Name', 'Workspace Analysis', 'Color', 'w', 'Position', [100, 100, 800, 600]);

% Plot the Reachable Workspace (Light Blue, semi-transparent background cloud)
scatter3(reachable_points(1,:), reachable_points(2,:), reachable_points(3,:), ...
    5, [0.2 0.5 0.9], 'filled', 'MarkerFaceAlpha', 0.1);
hold on;

% Plot the Dexterous Workspace (Solid Red core)
scatter3(dexterous_points(1,:), dexterous_points(2,:), dexterous_points(3,:), ...
    15, 'r', 'filled', 'MarkerFaceAlpha', 0.6);

% Show the Robot in the center for scale
show(DOF6_Arm, homeConfiguration(DOF6_Arm), 'Visuals', 'off');

% Formatting for the Report
title('Reachable vs. Dexterous Workspace: ABB IRB 120');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Reachable Workspace', 'Dexterous Workspace', 'Robot Base', 'Location', 'best');
axis equal; grid on; view(45, 30);