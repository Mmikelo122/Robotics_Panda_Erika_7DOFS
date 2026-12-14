%% PART 3: Επαλήθευση της panda_ikine(q0, p) στις 3 διαμορφώσεις του Part 1
fprintf('\n================== RUNNING PART 3 ==================\n');

% Αυτόματη εκτέλεση των προηγούμενων βημάτων αν λείπουν τα .mat αρχεία
if ~isfile('part1_data.mat')
    step1;
end
if ~isfile('part2_data.mat')
    step2;
end

% Φόρτωση του ρομπότ και των 3 τυχαίων διαμορφώσεων (Q_rand) από το Part 1
load('part1_data.mat', 'robot', 'Q_rand');

% Φόρτωση των 3 θέσεων άκρου (P_rand) από το Part 2
data2 = load('part2_data.mat');
if isfield(data2, 'P_rand')
    P_rand = data2.P_rand;
else
    P_rand = zeros(3, 3);
    for k = 1:3
        g0e_tmp = getTransform(robot, [Q_rand(:, k); 0; 0], 'panda_hand');
        P_rand(:, k) = g0e_tmp(1:3, 4);
    end
end

eeName    = 'panda_hand';
elbowName = 'panda_link4';

% Αρχική διαμόρφωση εκκίνησης q0 (7x1) διαφορετική από τις 3 τυχαίες
q0 = [0; -pi/4; 0; -3*pi/4; 0; pi/2; pi/4];

% Πίνακας 7x3 για αποθήκευση των 3 λύσεων του αντίστροφου κινηματικού
Q_ik_sol = zeros(7, 3);

for k = 1:3
    % 1. Ανάκτηση της k-οστής διαμόρφωσης (Part 1) και θέσης-στόχου (Part 2)
    q_true   = Q_rand(:, k);
    p_target = P_rand(:, k);

    % Αρχικό ύψος αγκώνα της τυχαίας διαμόρφωσης (για σύγκριση)
    T_elbow_true = getTransform(robot, [q_true; 0; 0], elbowName);
    z_elbow_true = T_elbow_true(3, 4);

    % 2. Κλήση της συνάρτησης αντίστροφου κινηματικού panda_ikine(q0, p)
    q_sol = panda_ikine(q0, p_target);
    Q_ik_sol(:, k) = q_sol;

    % 3. Επαλήθευση λύσης μέσω ευθέως κινηματικού
    g0e_sol     = getTransform(robot, [q_sol; 0; 0], eeName);
    p_reached   = g0e_sol(1:3, 4);
    pos_error   = norm(p_target - p_reached);

    T_elbow_sol = getTransform(robot, [q_sol; 0; 0], elbowName);
    z_elbow_sol = T_elbow_sol(3, 4);

    % 4. Εκτύπωση αποτελεσμάτων επαλήθευσης
    fprintf('\n--- Διαμόρφωση %d ---\n', k);
    fprintf('Επιθυμητή θέση p_target  = [%.4f, %.4f, %.4f] m\n', p_target);
    fprintf('Θέση από IK   p_reached  = [%.4f, %.4f, %.4f] m\n', p_reached);
    fprintf('Σφάλμα θέσης  ||e||      = %.2e m\n', pos_error);
    fprintf('Ύψος αγκώνα (Part 1)     = %.4f m\n', z_elbow_true);
    fprintf('Ύψος αγκώνα (panda_ikine)= %.4f m  (Δz = %+.4f m)\n', ...
        z_elbow_sol, z_elbow_sol - z_elbow_true);

    % 5. Οπτική σύγκριση Αρχικής διαμόρφωσης vs Λύσης panda_ikine
    figure('Name', sprintf('Part 3 - Διαμόρφωση %d: Επαλήθευση & Ύψος Αγκώνα', k), ...
        'Position', [100 100 1000 450]);

    subplot(1, 2, 1);
    show(robot, [q_true; 0; 0], 'PreservePlot', false); hold on;
    plot3(p_target(1), p_target(2), p_target(3), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    title(sprintf('Αρχική Διαμόρφωση %d (z_{αγκώνα} = %.3f m)', k, z_elbow_true));
    view(135, 25); grid on;

    subplot(1, 2, 2);
    show(robot, [q_sol; 0; 0], 'PreservePlot', false); hold on;
    plot3(p_target(1), p_target(2), p_target(3), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
    title(sprintf('panda\\_ikine(q0, p) (z_{αγκώνα} = %.3f m)', z_elbow_sol));
    view(135, 25); grid on;
end

% Αποθήκευση αποτελεσμάτων του Part 3
save('part3_data.mat', 'Q_ik_sol', 'q0');
fprintf('\nΤα αποτελέσματα του Part 3 αποθηκεύτηκαν στο part3_data.mat.\n');