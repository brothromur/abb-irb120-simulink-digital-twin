% --- 1. Define Natural Frequencies (Stiffness) ---
% Base joints need to be stiff 
wn_base = 30; 
kp_base = wn_base^2;       
kd_base = 2 * wn_base;      

% Wrist joints should be softer (e.g., wn = 15 rad/s)
wn_wrist = 15;
kp_wrist = wn_wrist^2;      % 225
kd_wrist = 2 * wn_wrist;    % 30

% --- 2. Construct the 6x6 Diagonal Matrices ---
% Map the gains to [J1, J2, J3, J4, J5, J6]
Kp = diag([kp_base, kp_base, kp_base, kp_wrist, kp_wrist, kp_wrist]);
Kd = diag([kd_base, kd_base, kd_base, kd_wrist, kd_wrist, kd_wrist]);