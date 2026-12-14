%% PART 5: Δοκιμή moveJ(q0, pg, alpha) για 3 τυχαίες κινήσεις
fprintf('\n================== RUNNING PART 5 ==================\n');

if ~isfile('part1_data.mat')
    step1;
end
if ~isfile('part2_data.mat')
    step2;
end

load('part1_data.mat', 'robot', 'Q_rand');
data2 = load('part2_data.mat');
if isfield(data2, 'P_rand')
    P_rand = data2.P_rand;
else
    P_rand = zeros(3, 3);
    for k = 1:3
        g_tmp = getTransform(robot, [Q_rand(:, k); 0; 0], 'panda_hand');
        P_rand(:, k) = g_tmp(1:3, 4);
    end
end

% 3 τυχαίες κινήσεις (διαφορετική αρχική διαμόρφωση -> στόχος pg)
q_init   = [0; -pi/4; 0; -3*pi/4; 0; pi/2; pi/4];
Q_starts = [q_init,       Q_rand(:, 1), Q_rand(:, 2)];
P_goals  = [P_rand(:, 1), P_rand(:, 2), P_rand(:, 3)];

Q_end_all = zeros(7, 3);

% 3 τυχαίες κινήσεις με 5-βάθμιο πολυώνυμο (alpha = 0)
for k = 1:3
    fprintf('\n--- Τυχαία Κίνηση %d (alpha = 0) ---', k);
    Q_end_all(:, k) = moveJ(Q_starts(:, k), P_goals(:, k), 0);
end

% Επαλήθευση και της παραβολικής μίξης (alpha = 1) στην 1η κίνηση
fprintf('\n--- Έλεγχος Παραβολικής Μίξης (alpha = 1) ---');
moveJ(Q_starts(:, 1), P_goals(:, 1), 1);

save('part5_data.mat', 'Q_starts', 'P_goals', 'Q_end_all');
fprintf('\nΤα αποτελέσματα του Part 5 αποθηκεύτηκαν στο part5_data.mat.\n');