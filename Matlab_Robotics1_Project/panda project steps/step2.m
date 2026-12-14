%% Μέρος 2: Θέση, προσανατολισμός άκρου και έλεγχος ro2qu / qu2ro
fprintf('\n=== Μέρος 2: Πίνακας Στροφής & Μοναδιαία Quaternions ===\n');

if ~isfile('part1_data.mat')
    step1;
end
load('part1_data.mat', 'robot', 'Q_rand');

P_rand = zeros(3, 3);

for k = 1:3
    q_current = Q_rand(:, k);
    q_full = [q_current; 0; 0];

    g0e = getTransform(robot, q_full, 'panda_hand');
    p = g0e(1:3, 4);
    R = g0e(1:3, 1:3);
    P_rand(:, k) = p;

    Q = ro2qu(R);
    R_check = qu2ro(Q);
    error_R = norm(R - R_check);

    fprintf('\n--- Διαμόρφωση q%d ---\n', k);
    fprintf('Γωνίες αρθρώσεων q%d (rad):\n', k);
    disp(q_current');

    fprintf('Θέση άκρου p%d (m):\n', k);
    disp(p');

    fprintf('Πίνακας στροφής R%d:\n', k);
    disp(R);

    fprintf('Μοναδιαίο quaternion Q%d = ro2qu(R%d) [eta, ex, ey, ez]:\n', k, k);
    disp(Q');

    fprintf('Ανακατασκευασμένος πίνακας R_check = qu2ro(Q%d):\n', k);
    disp(R_check);

    fprintf('Σφάλμα επαλήθευσης ||R - R_check|| = %.2e\n', error_R);
end

save('part2_data.mat', 'P_rand');
fprintf('\nΑποθηκεύτηκαν οι θέσεις P_rand στο part2_data.mat.\n');
