function q_end = moveL(q0, pg, Qg)
% MOVEL Ευθύγραμμη κίνηση στον χώρο εργασίας (Operational Space)
% - 5-βάθμιο πολυώνυμο για θέση p_d(t) και γωνία theta(t)
% - Προσανατολισμός R_d(t) = R0 * Rot(k, theta(t)) μέσω skew-symmetric Rodrigues
% - Πλήρης 6x7 Ιακωβιανή & ζυγισμένος δεξιός ψευδοαντίστροφος (1-3 > 4 > 5-7)
% - Ανοιχτός βρόχος (χωρίς ελεγκτές/ανάδραση σφάλματος)
%
% Είσοδοι:
%   q0 : Αρχική διαμόρφωση αρθρώσεων (7x1 σε rad)
%   pg : Επιθυμητή τελική θέση άκρου (3x1 σε m)
%   Qg : Επιθυμητός τελικός προσανατολισμός σε μοναδιαίο quaternion (4x1)
%
% Έξοδος (προαιρετική):
%   q_end : Τελική διαμόρφωση αρθρώσεων (7x1 σε rad)

    q  = q0(:);
    pg = pg(:);

    % 1. Φόρτωση μοντέλου Panda
    persistent robot
    if isempty(robot)
        robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    end
    eeName = 'panda_hand';

    % 2. Αρχική θέση p0 & προσανατολισμός R0 στο t = 0
    g0 = getTransform(robot, [q; 0; 0], eeName);
    p0 = g0(1:3, 4);
    R0 = g0(1:3, 1:3);

    % Τελικός πίνακας στροφής Rf από την είσοδο Qg (με τη βελτιωμένη qu2ro)
    Rf = qu2ro(Qg(:));

    % 3. Σχετική στροφή R_rel = R0' * Rf = Rot(k, theta_f) -> (k, theta_f)
    R_rel   = R0' * Rf;
    cos_th  = min(max((trace(R_rel) - 1) / 2, -1), 1);
    theta_f = acos(cos_th);

    if theta_f < 1e-6
        % Μηδενική στροφή (σταθερός προσανατολισμός)
        theta_f = 0;
        k = [0; 0; 0];
    elseif (pi - theta_f) < 1e-4
        % Στροφή 180° (αποφυγή διαίρεσης με sin(pi) = 0)
        B = 0.5 * (R_rel + eye(3));
        [~, idx_max] = max(vecnorm(B));
        k = B(:, idx_max) / norm(B(:, idx_max));
    else
        % Γενική στροφή 0 < theta_f < pi
        k = (1 / (2 * sin(theta_f))) * [R_rel(3, 2) - R_rel(2, 3);
                                        R_rel(1, 3) - R_rel(3, 1);
                                        R_rel(2, 1) - R_rel(1, 2)];
        k = k / norm(k);
    end

    % Αντισυμμετρικός πίνακας S(k) (για Rodrigues) & άξονας k στο αδρανειακό {0}
    S_k        = skew(k);
    k_inertial = R0 * k;

    % 4. Χρόνος & συντελεστές 5-βάθμιου πολυωνύμου (v0=vf=0, a0=af=0)
    T  = 2.5;
    dt = 0.005;   % Μικρό dt για ακριβή ανοιχτού-βρόχου ολοκλήρωση
    t  = 0:dt:T;
    N  = length(t);

    % Συντελεστές για p_d(t): p0 -> pg
    kp3 = ( 10 / T^3) * (pg - p0);
    kp4 = (-15 / T^4) * (pg - p0);
    kp5 = (  6 / T^5) * (pg - p0);

    % Συντελεστές για theta(t): 0 -> theta_f
    kt3 = ( 10 / T^3) * theta_f;
    kt4 = (-15 / T^4) * theta_f;
    kt5 = (  6 / T^5) * theta_f;

    % Διαγώνιος πίνακας βαρών W (μικρότερο βάρος = μεγαλύτερη προτεραιότητα)
    % Αρθρώσεις 1-3 (1) > Άρθρωση 4 (5) > Αρθρώσεις 5-7 (10)
    W_inv = diag(1 ./ [1; 1; 1; 5; 10; 10; 10]);

    % Πίνακες αποθήκευσης επιθυμητής τροχιάς & λύσης αρθρώσεων
    P_d_traj = zeros(3, N);
    R_d_traj = zeros(3, 3, N);
    Q_traj   = zeros(7, N);
    dQ_traj  = zeros(7, N);

    % 5. Σχεδίαση Τροχιάς g_d(t) (Rodrigues) -> Ζυγισμένο Αντίστροφο Κινηματικό
    for i = 1:N
        ti = t(i);
        Q_traj(:, i) = q;

        % Α. Επιθυμητή θέση & γραμμική ταχύτητα (ευθεία γραμμή)
        p_d  = p0 + kp3*ti^3 + kp4*ti^4 + kp5*ti^5;
        dp_d =    3*kp3*ti^2 + 4*kp4*ti^3 + 5*kp5*ti^4;
        P_d_traj(:, i) = p_d;

        % Β. Επιθυμητή γωνία theta(t), ρυθμός dtheta(t) & πίνακας R_d(t) με Rodrigues
        theta_t  = kt3*ti^3 + kt4*ti^4 + kt5*ti^5;
        dtheta_t = 3*kt3*ti^2 + 4*kt4*ti^3 + 5*kt5*ti^4;

        Rot_k_th          = eye(3) + sin(theta_t)*S_k + (1 - cos(theta_t))*(S_k * S_k);
        R_d_traj(:, :, i) = R0 * Rot_k_th;

        % Γωνιακή ταχύτητα άκρου στο αδρανειακό πλαίσιο {0}
        w_d = k_inertial * dtheta_t;

        % Γενικευμένη ταχύτητα άκρου v_d = [dp_d; w_d] (6x1)
        v_d = [dp_d; w_d];

        % Γ. Πλήρης 6x7 Ιακωβιανή [Jp; Jw] (MATLAB: 4:6 = γραμμική, 1:3 = γωνιακή)
        J_ee = geometricJacobian(robot, [q; 0; 0], eeName);
        J    = [J_ee(4:6, 1:7); J_ee(1:3, 1:7)];

        % Δ. Ζυγισμένος δεξιός ψευδοαντίστροφος: J_W^+ = W^(-1) J^T (J W^(-1) J^T)^(-1)
        J_pinv_W      = (W_inv * J') / (J * W_inv * J');
        dq            = J_pinv_W * v_d;
        dQ_traj(:, i) = dq;

        % Ε. Ολοκλήρωση αρθρώσεων για το επόμενο χρονικό βήμα
        if i < N
            q = q + dq * dt;
        end
    end

    q_end = Q_traj(:, end);

    % 6. Ευθύ Κινηματικό για το πραγματικό 3D μονοπάτι του άκρου P_traj
    P_traj = zeros(3, N);
    for i = 1:N
        g_i = getTransform(robot, [Q_traj(:, i); 0; 0], eeName);
        P_traj(:, i) = g_i(1:3, 4);
    end
    pf      = P_traj(:, end);
    R_final = g_i(1:3, 1:3);

    % Τελικός έλεγχος σφαλμάτων & μέγιστης απόκλισης από την ευθεία
    pos_err     = norm(pg - pf);
    R_err_final = R_final' * R_d_traj(:, :, end);
    ori_err_deg = rad2deg(acos(min(max((trace(R_err_final) - 1) / 2, -1), 1)));

    line_vec = pg - p0;
    line_len = norm(line_vec);
    max_dev  = 0;
    if line_len > 1e-6
        for i = 1:N
            dist_i = norm(cross(P_traj(:, i) - p0, line_vec)) / line_len;
            if dist_i > max_dev
                max_dev = dist_i;
            end
        end
    end

    fprintf('\n[moveL - Rodrigues R_d(t) = R0*Rot(k,theta(t)) | W = diag(1,1,1,5,10,10,10)]\n');
    fprintf('  p0 = [%.3f, %.3f, %.3f] m -> pg = [%.3f, %.3f, %.3f] m\n', p0, pg);
    fprintf('  Συνολική γωνία στροφής θ_f    = %.2f deg\n', rad2deg(theta_f));
    fprintf('  Τελικό σφάλμα θέσης           = %.2e m\n', pos_err);
    fprintf('  Τελικό σφάλμα προσανατολισμού = %.3f deg\n', ori_err_deg);
    fprintf('  Μέγιστη απόκλιση από ευθεία   = %.3f mm\n', max_dev * 1000);

    % 7. Γραφήματα: Αριστερά 3D Animation | Δεξιά Θέσεις q(t) & Ταχύτητες dq/dt
    if ~ishandle(60)
        figure(60);
        set(60, 'Name', 'moveL (Χώρος Εργασίας)', 'Position', [80 100 1220 620]);
    else
        figure(60);
        clf(60);
    end

    subplot(2, 2, 2);
    plot(t, Q_traj', 'LineWidth', 1.4);
    grid on; ylabel('q (rad)');
    title('Θέσεις Αρθρώσεων q(t)');
    legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', ...
           'Location', 'eastoutside', 'FontSize', 7);

    subplot(2, 2, 4);
    plot(t, dQ_traj', 'LineWidth', 1.4);
    grid on; xlabel('Χρόνος t (s)'); ylabel('dq/dt (rad/s)');
    title('Ταχύτητες Αρθρώσεων (Προτεραιότητα 1-3 > 4 > 5-7)');

    % 3D Animation & real-time χάραξη ευθύγραμμου μονοπατιού
    ax3d = subplot(2, 2, [1 3]);
    show(robot, [Q_traj(:, 1); 0; 0], 'Parent', ax3d, 'PreservePlot', false, 'Frames', 'off');
    hold(ax3d, 'on');

    h_line = plot3(ax3d, P_d_traj(1, :), P_d_traj(2, :), P_d_traj(3, :), 'y--', 'LineWidth', 1.8);
    h_p0   = plot3(ax3d, p0(1), p0(2), p0(3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
    h_pg   = plot3(ax3d, pg(1), pg(2), pg(3), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    h_path = plot3(ax3d, P_traj(1, 1), P_traj(2, 1), P_traj(3, 1), 'c-', 'LineWidth', 2.5);

    grid(ax3d, 'on');
    axis(ax3d, 'equal');
    xlim(ax3d, [-0.9 0.9]); ylim(ax3d, [-0.9 0.9]); zlim(ax3d, [-0.1 1.2]);
    view(ax3d, 135, 25);
    xlabel(ax3d, 'X (m)'); ylabel(ax3d, 'Y (m)'); zlabel(ax3d, 'Z (m)');
    title(ax3d, sprintf('moveL (Απόκλιση από ευθεία: %.2f mm)', max_dev * 1000));
    legend(ax3d, [h_path, h_line, h_p0, h_pg], ...
           {'Μονοπάτι Άκρου (moveL)', 'Επιθυμητή Ευθεία p_d(t)', ...
            'Αρχή p_0', 'Στόχος p_g'}, ...
           'Location', 'southeast', 'AutoUpdate', 'off');

    step_anim = 10;
    for i = 1:step_anim:N
        show(robot, [Q_traj(:, i); 0; 0], 'Parent', ax3d, ...
             'PreservePlot', false, 'Frames', 'off');
        set(h_path, 'XData', P_traj(1, 1:i), ...
                    'YData', P_traj(2, 1:i), ...
                    'ZData', P_traj(3, 1:i));
        drawnow;
    end
    show(robot, [Q_traj(:, end); 0; 0], 'Parent', ax3d, ...
         'PreservePlot', false, 'Frames', 'off');
    set(h_path, 'XData', P_traj(1, :), 'YData', P_traj(2, :), 'ZData', P_traj(3, :));
    drawnow;
    hold(ax3d, 'off');
end

% --- Τοπική βοηθητική συνάρτηση: Αντισυμμετρικός πίνακας S(k) ---
function S = skew(v)
    S = [  0,   -v(3),  v(2);
          v(3),   0,   -v(1);
         -v(2),  v(1),   0  ];
end