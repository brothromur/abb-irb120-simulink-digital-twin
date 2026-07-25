clc; close all;

% Run the Simulink Model 
modelName = 'step02_dynamicModeling'; 
disp(['Running Simulink model: ', modelName, '...']);

% Capture the output into the 'out' object
out = sim(modelName);

try
    if isnumeric(out.tau_simscape)
        % Fallback: If "To Workspace" is set to "Array"
        t = out.tout;
        tau_sim = squeeze(out.tau_simscape);
        tau_ana = squeeze(out.tau_analytical);
    else
        % Default: If "To Workspace" is set to "Timeseries"
        t = out.tau_simscape.Time;
        tau_sim = squeeze(out.tau_simscape.Data);  
        tau_ana = squeeze(out.tau_analytical.Data); 
    end
catch ME
    disp('✘ Error extracting data. Check that the "To Workspace" blocks in Simulink are named EXACTLY "tau_simscape" and "tau_analytical".');
    rethrow(ME);
end

t = t(:); 

% If squeeze made the data [6 x N] instead of [N x 6], transpose it (')
if size(tau_sim, 1) == 6 && size(tau_sim, 2) > 6
    tau_sim = tau_sim';
end
if size(tau_ana, 1) == 6 && size(tau_ana, 2) > 6
    tau_ana = tau_ana';
end

% 3. Plot the Results (2x3 Subplot for the 6 Joints)
figure('Name', 'Dynamic Validation: Analytical vs Simscape', 'Position', [100, 100, 1200, 800]);

for i = 1:6
    subplot(2, 3, i);
    hold on; grid on;
    
    % Ignore the first 0.05 seconds to bypass the numerical impulse
    valid_idx = t > 0.05; 
    
    % Plot Simscape (Thick Blue Line)
    plot(t(valid_idx), tau_sim(valid_idx, i), 'b-', 'LineWidth', 2, 'DisplayName', 'Method 3: Simscape');
    
    % Plot Analytical (Dashed Red Line on top)
    plot(t(valid_idx), tau_ana(valid_idx, i), 'r--', 'LineWidth', 2, 'DisplayName', 'Method 1: Analytical');
    
    % Formatting
    title(sprintf('Joint %d Torque', i), 'FontSize', 12, 'FontWeight', 'bold');
    xlabel('Time [s]');
    ylabel('\tau [Nm]');
    
    % Optional: Force the Y-axis to zoom in so it doesn't auto-scale to 1500
    % ylim([-15, 15]); % Uncomment and adjust if the curves still look flat
    
    if i == 1
        legend('Location', 'best');
    end
end

sgtitle('Dynamic Validation: Analytical Torques vs. Simscape Physics Engine', 'FontSize', 16, 'FontWeight', 'bold');
disp('✔ Plot generated successfully.');