DOF6_Arm.DataFormat = 'column'; 
DOF6_Arm.Gravity = [0 0 -9.81];

endEffectorName = 'tool0'; 

% Initialize the IK Solver
ik = inverseKinematics('RigidBodyTree', DOF6_Arm);

% Define the weights [Orientation(x,y,z), Translation(x,y,z)]
weights = [0 0 0 1 1 1]; 

% Define the Target 
targetXYZ = [0.3; 0.2; 0.4];

% Since orientation weights are 0, the rotation matrix doesn't heavily matter
targetPose = trvec2tform(targetXYZ'); 

% Set Initial Guess
% The solver is numerical, so it needs a starting point. 
% For the start of a trajectory, use the home position.
% For the end of a trajectory, use the start position as the guess.
initialGuess = homeConfiguration(DOF6_Arm);

[targetJointAngles, solutionInfo] = ik(endEffectorName, targetPose, weights, initialGuess);

disp('--- IK Solution ---');
disp(['Solver Status: ', solutionInfo.Status]);
disp('Calculated Target Joint Angles (Radians):');
disp(targetJointAngles);
