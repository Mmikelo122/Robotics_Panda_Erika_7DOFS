%% PART 2: Load the 3 Configurations from Part 1 and Test ro2qu & qu2ro
fprintf('\n================ RUNNING PART 2 ================\n');

% Load the saved robot and the 3 random configurations (Q_rand) from Part 1
load('part1_data.mat', 'robot', 'Q_rand');

% Matrix 3x3 to store the 3 end-effector positions p (needed later for Part 3)
P_rand = zeros(3, 3);

for k = 1:3
    % 1. Retrieve the k-th random configuration saved in Part 1
    q_current = Q_rand(:, k);
    q_full = [q_current; 0; 0];
    
    % 2. Compute Forward Kinematics (4x4 homogeneous matrix g0e)
    g0e = getTransform(robot, q_full, 'panda_hand');
    
    % 3. Extract Position p (3x1) and Rotation Matrix R (3x3) (Lecture 2, Slide 27)
    p = g0e(1:3, 4);
    R = g0e(1:3, 1:3);
    
    % Save position p for Part 3
    P_rand(:, k) = p;
    
    % 4. Test custom function ro2qu: Convert R -> Quaternion Q
    Q = ro2qu(R);
    
    % 5. Test custom function qu2ro: Convert Q -> Rotation Matrix R_check
    R_check = qu2ro(Q);
    
    % 6. Calculate difference (error) between original R and reconstructed R_check
    error_R = norm(R - R_check);
    
    % 7. Print all results for configuration k
    fprintf('\n------------------------------------------------------\n');
    fprintf('   TESTING CONFIGURATION q%d (from Part 1)\n', k);
    fprintf('------------------------------------------------------\n');
    fprintf('Joint Angles q%d (rad):\n', k);
    disp(q_current');
    
    fprintf('End-Effector Position p%d (m):\n', k);
    disp(p');
    
    fprintf('End-Effector Rotation Matrix R%d:\n', k);
    disp(R);
    
    fprintf('Converted Unit Quaternion Q%d = ro2qu(R%d) [eta, ex, ey, ez]:\n', k, k);
    disp(Q');
    
    fprintf('Reconstructed Rotation Matrix R_check = qu2ro(Q%d):\n', k);
    disp(R_check);
    
    fprintf('Verification Error ||R - R_check|| = %.2e\n', error_R);
end

% Save the calculated positions P_rand into the .mat file so Part 3 can use them
save('part2_data.mat', 'P_rand');
fprintf('\n[Part 2 Complete: Saved end-effector positions P_rand into part2_data.mat]\n');

%% ==================== LOCAL FUNCTIONS FOR PART 2 ====================

% Function 1: Convert Rotation Matrix R (3x3) to Unit Quaternion Q (4x1)
function Q = ro2qu(R)
    % Trace and rotation angle theta (Lecture 2, Slide 15)
    tr = R(1,1) + R(2,2) + R(3,3);
    theta = real(acos((tr - 1) / 2));
    
    if abs(theta) < 1e-6
        % Zero rotation case (theta = 0) -> Slide 23 & 25
        Q = [1; 0; 0; 0];
        
    elseif abs(theta - pi) < 1e-6
        % 180 degrees rotation case (theta = pi) -> Slide 14
        eta = 0;
        kx = sqrt(max((R(1,1) + 1) / 2, 0));
        ky = sqrt(max((R(2,2) + 1) / 2, 0));
        kz = sqrt(max((R(3,3) + 1) / 2, 0));
        Q = [eta; kx; ky; kz];
        
    else
        % Normal case (0 < theta < pi) -> Slides 15 & 23
        k = (1 / (2 * sin(theta))) * [R(3,2) - R(2,3);
                                      R(1,3) - R(3,1);
                                      R(2,1) - R(1,2)];
        eta = cos(theta / 2);
        epsilon = k * sin(theta / 2);
        Q = [eta; epsilon];
    end
end

% Function 2: Convert Unit Quaternion Q (4x1) to Rotation Matrix R (3x3)
function R = qu2ro(Q)
    % Extract scalar part (eta) and vector part (epsilon) (Lecture 2, Slide 23)
    eta = Q(1);
    epsilon = Q(2:4);
    
    % Find angle theta (Lecture 2, Slide 23)
    theta = real(2 * acos(eta));
    
    if abs(theta) < 1e-6
        % Zero rotation case (theta = 0) -> Identity matrix I3 (Slide 14)
        R = eye(3);
    else
        % Normal case: Find axis k (Slide 23) and matrix R (Slide 14)
        k = epsilon / sin(theta / 2);
        kx = k(1);
        ky = k(2);
        kz = k(3);
        
        st = sin(theta);
        ct = cos(theta);
        vt = 1 - ct;
        
        R = [kx^2*vt + ct,      kx*ky*vt - kz*st,  kx*kz*vt + ky*st;
             kx*ky*vt + kz*st,  ky^2*vt + ct,      ky*kz*vt - kx*st;
             kx*kz*vt - ky*st,  ky*kz*vt + kx*st,  kz^2*vt + ct];
    end
end