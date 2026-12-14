%% Μέρος 3: Επαλήθευση της panda_ikine(q0, p) στις 3 διαμορφώσεις του Μέρους 1
fprintf('\n=== Μέρος 3: Αντίστροφο Κινηματικό & Ύψος Αγκώνα ===\n');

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
        g0e_tmp = getTransform(robot, [Q_rand(:, k); 0; 0], 'panda_hand');
        P_rand(:, k) = g0e_tmp(1:3, 4);
    end
end

eeName = 'panda_hand';
elbowName = 'panda_link4';
keyBodies = {'panda_link2', 'panda_link4', 'panda_link6', eeName};

q0 = [0; -pi/4; 0; -3*pi/4; 0; pi/2; pi/4];
Q_ik_sol = zeros(7, 3);

for k = 1:3
    q_true = Q_rand(:, k);
    p_target = P_rand(:, k);

    T_elbow_true = getTransform(robot, [q_true; 0; 0], elbowName);
    z_elbow_true = T_elbow_true(3, 4);

    q_sol = panda_ikine(q0, p_target);
    Q_ik_sol(:, k) = q_sol;

    g0e_sol = getTransform(robot, [q_sol; 0; 0], eeName);
    p_reached = g0e_sol(1:3, 4);
    pos_error = norm(p_target - p_reached);

    T_elbow_sol = getTransform(robot, [q_sol; 0; 0], elbowName);
    z_elbow_sol = T_elbow_sol(3, 4);

    fprintf('\n--- Διαμόρφωση %d ---\n', k);
    fprintf('Επιθυμητή θέση p_target   = [%.4f, %.4f, %.4f] m\n', p_target);
    fprintf('Θέση από IK    p_reached  = [%.4f, %.4f, %.4f] m\n', p_reached);
    fprintf('Σφάλμα θέσης   ||e||      = %.2e m\n', pos_error);
    fprintf('Ύψος αγκώνα (Μέρος 1)     = %.4f m\n', z_elbow_true);
    fprintf('Ύψος αγκώνα (panda_ikine) = %.4f m  (Δz = %+.4f m)\n', ...
            z_elbow_sol, z_elbow_sol - z_elbow_true);

    % Κοινά ζουμαρισμένα όρια για άμεση οπτική σύγκριση των δύο διαμορφώσεων
    pts = [[0; 0; 0], p_target];
    for b = 1:numel(keyBodies)
        T1 = getTransform(robot, [q_true; 0; 0], keyBodies{b});
        T2 = getTransform(robot, [q_sol; 0; 0], keyBodies{b});
        pts = [pts, T1(1:3, 4), T2(1:3, 4)]; %#ok<AGROW>
    end
    pad = 0.16;
    cx = 0.5 * (min(pts(1, :)) + max(pts(1, :)));
    cy = 0.5 * (min(pts(2, :)) + max(pts(2, :)));
    z_min = max(-0.05, min(pts(3, :)) - 0.06);
    z_max = max(pts(3, :)) + pad;
    span = max([max(pts(1, :)) - min(pts(1, :)) + 2*pad, ...
                max(pts(2, :)) - min(pts(2, :)) + 2*pad, ...
                z_max - z_min]);
    x_lim = cx + [-0.5 0.5] * span;
    y_lim = cy + [-0.5 0.5] * span;
    z_lim = [z_min, z_min + span];

    figure('Name', sprintf('Μέρος 3 - Διαμόρφωση %d: Επαλήθευση & Ύψος Αγκώνα', k), ...
           'Position', [100 120 1160 540]);

    subplot(1, 2, 1);
    show(robot, [q_true; 0; 0], 'PreservePlot', false, 'Frames', 'off'); hold on;
    plot3(p_target(1), p_target(2), p_target(3), 'ro', 'MarkerSize', 9, 'MarkerFaceColor', 'r');
    axis equal;
    xlim(x_lim); ylim(y_lim); zlim(z_lim);
    view(135, 25); grid on;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title(sprintf('Αρχική Διαμόρφωση %d (z_{αγκώνα} = %.3f m)', k, z_elbow_true));

    subplot(1, 2, 2);
    show(robot, [q_sol; 0; 0], 'PreservePlot', false, 'Frames', 'off'); hold on;
    plot3(p_target(1), p_target(2), p_target(3), 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
    axis equal;
    xlim(x_lim); ylim(y_lim); zlim(z_lim);
    view(135, 25); grid on;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title(sprintf('panda\\_ikine(q0, p) (z_{αγκώνα} = %.3f m)', z_elbow_sol));
end

save('part3_data.mat', 'Q_ik_sol', 'q0');
fprintf('\nΑποθηκεύτηκαν τα δεδομένα του Μέρους 3 στο part3_data.mat.\n');
