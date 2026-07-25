function q = inverse_kinematics(T06)
    % ==========================================
    % 1. EXTRACT TARGET POSITION & ORIENTATION
    % ==========================================
    px = T06(1,4); py = T06(2,4); pz = T06(3,4);
    nx = T06(1,3); ny = T06(2,3); nz = T06(3,3);
    
    % ==========================================
    % 2. WRIST CENTER CALCULATION
    % ==========================================
    d6 = 0.072;
    wx = px - d6 * nx;
    wy = py - d6 * ny;
    wz = pz - d6 * nz;
    
    % ==========================================
    % 3. ROBOT PHYSICAL PARAMETERS (ABB IRB 120)
    % ==========================================
    d1 = 0.290; a2 = 0.270; a3 = 0.070; d4 = 0.302; 
    L3 = sqrt(a3^2 + d4^2); 
    
    % ==========================================
    % 4. SOLVE BASE & ARM ANGLES (q1, q2, q3)
    % ==========================================
    q1 = atan2(wy, wx);
    
    r = sqrt(wx^2 + wy^2); 
    s = wz - d1;
    
    D = (r^2 + s^2 - a2^2 - L3^2) / (2 * a2 * L3);
    D = max(min(D,1),-1); 
    
    phi = atan2(sqrt(1 - D^2), D); 
    q3 = phi - atan2(d4, a3);      
    
    M = a2 + a3*cos(q3) - d4*sin(q3);
    N = a3*sin(q3) + d4*cos(q3);
    
    % EXACT ALGEBRAIC FIX FOR q2
    q2 = atan2(M*r - N*s, M*s + N*r);
    
    % ==========================================
    % 5. SOLVE SPHERICAL WRIST ANGLES (q4, q5, q6)
    % ==========================================
    T03 = forward_kinematics([q1 q2 q3]);
    
    R03 = T03(1:3,1:3);
    R06 = T06(1:3,1:3);
    R36 = R03' * R06;
    
    q5 = atan2( sqrt(R36(1,3)^2 + R36(2,3)^2), R36(3,3) );
    
    if abs(sin(q5)) < 1e-6
        q4 = 0;
        q6 = atan2(R36(2,1), R36(1,1));
    else
        % EXACT ALGEBRAIC FIX FOR WRIST (Added negative signs)
        q4 = atan2(-R36(2,3), -R36(1,3));
        q6 = atan2(-R36(3,2),  R36(3,1));
    end
    
    q = [q1 q2 q3 q4 q5 q6];
end