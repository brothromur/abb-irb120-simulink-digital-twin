simOut = sim('step01_kinematicsVelocityModel.slx');

J_raw = squeeze(simOut.jacobian.Data(:,:,end));
% Flip the jacobian extracted by simulink since it's given 
% in the form of [Jw Jv]
J_standard = [J_raw(4:6, :); J_raw(1:3, :)];

disp('Method 3 (Simulink Jacobian Matrix):');
disp(J_standard);