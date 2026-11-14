%% PART 1: Define Robot, Generate & Save 3 Random Configurations
fprintf('================ RUNNING PART 1 ================\n');

% Load the Panda robot model with column vectors
robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");

% Fix random seed so the 3 random configurations are repeatable
rng(10);

% Matrix 7x3 to store the 3 random joint configurations (each column is a 7x1 vector)
Q_rand = zeros(7, 3);

figure('Name', 'Part 1: 3 Random Configurations');

for k = 1:3
    % Generate 7 random joint angles between -pi/2 and +pi/2 (in rad)
    q_7dof = -pi/2 + pi * rand(7, 1);
    
    % Store the k-th random configuration in column k of Q_rand
    Q_rand(:, k) = q_7dof;
    
    % Print the generated angles in Command Window
    fprintf('\nPart 1 - Saved Random Configuration q%d (rad):\n', k);
    disp(q_7dof');
    
    % Add two zeros at the end for the 2 finger joints (total 9x1 vector)
    q_full = [q_7dof; 0; 0];
    
    % Plot the robot in 3D
    subplot(1, 3, k);
    show(robot, q_full);
    title(['Configuration q', num2str(k)]);
end

% Explicitly extract q1, q2, q3 and save everything to a .mat file for Part 2 & Part 3
q1 = Q_rand(:, 1);
q2 = Q_rand(:, 2);
q3 = Q_rand(:, 3);

save('part1_data.mat', 'robot', 'Q_rand', 'q1', 'q2', 'q3');
fprintf('\n[Part 1 Complete: Saved q1, q2, q3 into part1_data.mat]\n');