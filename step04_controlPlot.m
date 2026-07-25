% 1. --- ROBUST DATA EXTRACTION ---
if isa(out.pos_current, 'timeseries')
    t_sim = out.pos_current.Time;         % Extract pure numeric time array
    pos_raw = out.pos_current.Data;       % Extract pure numeric data array
else
    t_sim = out.tout;                     % Fallback for array export format
    pos_raw = out.pos_current;
end

% Force the data into a clean N x 3 matrix
pos_actual = squeeze(pos_raw);
if size(pos_actual, 2) ~= 3
    pos_actual = pos_actual'; % Transpose to N x 3 if it squeezed the wrong way
end

% 2. The Desired Target
target_XYZ = [0.3, 0.2, 0.4];

% 3. Calculate Cartesian Error (Target - Actual)
error_xyz = target_XYZ - pos_actual; 

% 4. --- GENERATE THE PLOT ---
figure('Name', 'Method 3 Cartesian Tracking', 'Color', 'w', 'Position', [100, 100, 800, 600]);

% Top Plot: XYZ Trajectory vs Targets
subplot(2,1,1);
plot(t_sim, pos_actual(:,1), 'Color', '#E05C5C', 'LineWidth', 1.5); hold on;
plot(t_sim, pos_actual(:,2), 'Color', '#5CA8E0', 'LineWidth', 1.5);
plot(t_sim, pos_actual(:,3), 'Color', '#5CE08A', 'LineWidth', 1.5);
yline(target_XYZ(1), '--', 'Color', '#E05C5C');
yline(target_XYZ(2), '--', 'Color', '#5CA8E0');
yline(target_XYZ(3), '--', 'Color', '#5CE08A');
grid on;
title('Cartesian Position Tracking (Method 3)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Position (m)');
legend({'Actual X', 'Actual Y', 'Actual Z'}, 'Location', 'eastoutside');

% Bottom Plot: Tracking Error
subplot(2,1,2);
plot(t_sim, error_xyz(:,1), 'Color', '#E05C5C', 'LineWidth', 1.5); hold on;
plot(t_sim, error_xyz(:,2), 'Color', '#5CA8E0', 'LineWidth', 1.5);
plot(t_sim, error_xyz(:,3), 'Color', '#5CE08A', 'LineWidth', 1.5);
yline(0, 'k:'); % Zero reference line
grid on;
title('Cartesian Error to Target', 'FontSize', 12, 'FontWeight', 'bold');
xlabel('Time (s)');
ylabel('Error (m)');
legend({'e_X', 'e_Y', 'e_Z'}, 'Location', 'eastoutside');