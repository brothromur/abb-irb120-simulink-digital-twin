DOF6_Arm.DataFormat = 'column';
DOF6_Arm.Gravity = [0 0 -9.81]; 

% Setting up ik solver
endEffectorName = 'tool0'; 
ik = inverseKinematics('RigidBodyTree', DOF6_Arm);
weights = [1 1 1 1 1 1]; 

% Workpiece & tool definition
torch_length = 0.10; 
start_x = 0.35;      
weld_length = 0.20;  
num_points = 100;

% Path generation 
x_points = linspace(start_x, start_x + weld_length, num_points);
weave_amplitude = 0.07; 
weave_freq = 10;        
t_wave = linspace(0, 2*pi*weave_freq, num_points);
y_points = weave_amplitude * sin(t_wave);
z_points = zeros(1, num_points); 

goodGuess = homeConfiguration(DOF6_Arm);
goodGuess(2) = pi/6;  % Lean forward
goodGuess(3) = pi/4;  % Bend elbow
goodGuess(5) = pi/2;  % Point wrist down
initialGuess = goodGuess;

q_weave = zeros(6, num_points);

% Point the torch straight down at the plate
roll = 0;
pitch = pi/2; 
yaw = 0;
R_target = eul2tform([roll, pitch, yaw], 'XYZ');
tool_vector = R_target(1:3, 1:3) * [torch_length; 0; 0];

for i = 1:num_points
    P_tip = [x_points(i); y_points(i); z_points(i)];
    P_wrist = P_tip - tool_vector; 
    
    targetPose = R_target;
    targetPose(1:3, 4) = P_wrist;
    
    [q_sol, ~] = ik(endEffectorName, targetPose, weights, initialGuess);
    q_weave(:, i) = q_sol;
    
    % Safe solution
    initialGuess = q_sol; 
end

q_weave = unwrap(q_weave, [], 2);
q_weave = smoothdata(q_weave, 2, 'sgolay', 15);

% Path Assembly
q_home = zeros(6, 1);
q_complete_path = [q_home, q_weave]; 
t_complete = [0, linspace(2, 12, num_points)];

% Boundaries
qd_boundaries = zeros(6, 101);
qdd_boundaries = zeros(6, 101);
dt = 10 / 99; 
qd_boundaries(:, 2:101) = gradient(q_weave, dt);
qdd_boundaries(:, 2:101) = gradient(qd_boundaries(:, 2:101), dt);

qd_boundaries(:, 1) = 0;   qdd_boundaries(:, 1) = 0;  
qd_boundaries(:, 2) = 0;   qdd_boundaries(:, 2) = 0;  
qd_boundaries(:, 101) = 0; qdd_boundaries(:, 101) = 0; 
