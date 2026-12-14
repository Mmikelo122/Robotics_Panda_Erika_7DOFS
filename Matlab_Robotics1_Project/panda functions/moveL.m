function q_end = moveL(q0, pg, Qg)
% MOVEL Ευθύγραμμη κίνηση στον χώρο εργασίας (operational space) με
% 5-βάθμιο πολυώνυμο, κλειστό βρόχο CLIK, πλήρη 6x7 Ιακωβιανή, ζυγισμένο
% ψευδοαντίστροφο και αποφυγή ορίων αρθρώσεων στον μηδενοχώρο.
%   q0 : αρχική διαμόρφωση (7x1, rad)
%   pg : τελική θέση άκρου (3x1, m)
%   Qg : τελικός προσανατολισμός σε μοναδιαίο quaternion (4x1)

    q = q0(:);
    pg = pg(:);

    persistent robot q_min q_max q_mid q_rng
    if isempty(robot)
        robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
        q_min = zeros(7, 1);
        q_max = zeros(7, 1);
        for j = 1:7
            lims = robot.Bodies{j}.Joint.PositionLimits;
            q_min(j) = lims(1);
            q_max(j) = lims(2);
        end
        q_mid = 0.5 * (q_min + q_max);
        q_rng = q_max - q_min;
    end
    eeName = 'panda_hand';

    g0 = getTransform(robot, [q; 0; 0], eeName);
    p0 = g0(1:3, 4);
    R0 = g0(1:3, 1:3);
    Rf = qu2ro(Qg(:));

    % Σχετική στροφή R_rel = R0'*Rf -> άξονας-γωνία (k, theta_f)
    R_rel = R0' * Rf;
    cos_th = min(max((trace(R_rel) - 1) / 2, -1), 1);
    theta_f = acos(cos_th);

    if theta_f < 1e-6
        theta_f = 0;
        k = [0; 0; 0];
    elseif (pi - theta_f) < 1e-4
        B = 0.5 * (R_rel + eye(3));
        [~, idx_max] = max(vecnorm(B));
        k = B(:, idx_max) / norm(B(:, idx_max));
    else
        k = (1 / (2 * sin(theta_f))) * [R_rel(3, 2) - R_rel(2, 3);
                                        R_rel(1, 3) - R_rel(3, 1);
                                        R_rel(2, 1) - R_rel(1, 2)];
        k = k / norm(k);
    end

    S_k = skew(k);
    k_inertial = R0 * k;

    T = 2.5;
    dt = 0.005;
    t = 0:dt:T;
    N = length(t);

    % Συντελεστές 5-βάθμιου πολυωνύμου για θέση και γωνία στροφής
    kp3 = ( 10 / T^3) * (pg - p0);
    kp4 = (-15 / T^4) * (pg - p0);
    kp5 = (  6 / T^5) * (pg - p0);

    kt3 = ( 10 / T^3) * theta_f;
    kt4 = (-15 / T^4) * theta_f;
    kt5 = (  6 / T^5) * theta_f;

    % Κέρδη ανάδρασης CLIK (θέσης & προσανατολισμού) και μηδενοχώρου ορίων
    Kp = 15.0;
    Ko = 15.0;
    k_center = 3.0;
    k_barrier = 0.15;

    % Βάρη προτεραιότητας: αρθρώσεις 1-3 > άρθρωση 4 > αρθρώσεις 5-7
    W_inv = diag(1 ./ [1; 1; 1; 5; 10; 10; 10]);

    P_d_traj = zeros(3, N);
    P_traj = zeros(3, N);
    R_d_traj = zeros(3, 3, N);
    Q_traj = zeros(7, N);
    dQ_traj = zeros(7, N);

    for i = 1:N
        ti = t(i);
        Q_traj(:, i) = q;

        g_cur = getTransform(robot, [q; 0; 0], eeName);
        p_cur = g_cur(1:3, 4);
        R_cur = g_cur(1:3, 1:3);
        P_traj(:, i) = p_cur;

        p_d  = p0 + kp3*ti^3 + kp4*ti^4 + kp5*ti^5;
        dp_d =    3*kp3*ti^2 + 4*kp4*ti^3 + 5*kp5*ti^4;
        P_d_traj(:, i) = p_d;

        theta_t  = kt3*ti^3 + kt4*ti^4 + kt5*ti^5;
        dtheta_t = 3*kt3*ti^2 + 4*kt4*ti^3 + 5*kt5*ti^4;

        Rot_k_th = eye(3) + sin(theta_t)*S_k + (1 - cos(theta_t))*(S_k * S_k);
        R_d = R0 * Rot_k_th;
        R_d_traj(:, :, i) = R_d;

        w_d = k_inertial * dtheta_t;

        % Σφάλματα θέσης & προσανατολισμού για κλειστό βρόχο (CLIK)
        e_p = p_d - p_cur;
        e_o = 0.5 * (cross(R_cur(:, 1), R_d(:, 1)) + ...
                     cross(R_cur(:, 2), R_d(:, 2)) + ...
                     cross(R_cur(:, 3), R_d(:, 3)));
        v_cmd = [dp_d + Kp * e_p; w_d + Ko * e_o];

        % Πλήρης 6x7 Ιακωβιανή [Jp; Jw] (στο MATLAB: 4:6 γραμμική, 1:3 γωνιακή)
        J_ee = geometricJacobian(robot, [q; 0; 0], eeName);
        J = [J_ee(4:6, 1:7); J_ee(1:3, 1:7)];

        % Ζυγισμένος δεξιός ψευδοαντίστροφος και προβολή στον μηδενοχώρο
        J_pinv_W = (W_inv * J') / (J * W_inv * J' + 1e-8 * eye(6));
        N_W = eye(7) - J_pinv_W * J;

        % Αποφυγή φυσικών ορίων αρθρώσεων στον μηδενοχώρο (ομαλή περιβάλλουσα)
        env = sin(pi * ti / T);
        d_lo = max(q - q_min, 0.05);
        d_hi = max(q_max - q, 0.05);
        grad_jla = -k_center * ((q - q_mid) ./ (q_rng .^ 2)) ...
                   + k_barrier * (1 ./ (d_lo .^ 2) - 1 ./ (d_hi .^ 2));

        dq = J_pinv_W * v_cmd + env * (N_W * grad_jla);
        dQ_traj(:, i) = dq;

        if i < N
            q = q + dq * dt;
        end
    end

    q_end = Q_traj(:, end);
    pf = P_traj(:, end);
    R_final = R_cur;

    pos_err = norm(pg - pf);
    R_err_final = R_final' * R_d_traj(:, :, end);
    ori_err_deg = rad2deg(acos(min(max((trace(R_err_final) - 1) / 2, -1), 1)));

    line_vec = pg - p0;
    line_len = norm(line_vec);
    max_dev = 0;
    if line_len > 1e-6
        for i = 1:N
            dist_i = norm(cross(P_traj(:, i) - p0, line_vec)) / line_len;
            if dist_i > max_dev
                max_dev = dist_i;
            end
        end
    end

    fprintf('\n[moveL | CLIK + W = diag(1,1,1,5,10,10,10)]\n');
    fprintf('  p0 = [%.3f, %.3f, %.3f] m -> pg = [%.3f, %.3f, %.3f] m\n', p0, pg);
    fprintf('  Γωνία στροφής θ_f             = %.2f deg\n', rad2deg(theta_f));
    fprintf('  Τελικό σφάλμα θέσης           = %.2e m\n', pos_err);
    fprintf('  Τελικό σφάλμα προσανατολισμού = %.4f deg\n', ori_err_deg);
    fprintf('  Μέγιστη απόκλιση από ευθεία   = %.3f mm\n', max_dev * 1000);

    % Όρια 3D αξόνων προσαρμοσμένα στο ρομπότ και στην τροχιά
    keyBodies = {'panda_link2', 'panda_link4', 'panda_link6'};
    sampleIdx = round(linspace(1, N, 5));
    pts = [[0; 0; 0], P_traj, P_d_traj];
    for idx = sampleIdx
        qf = [Q_traj(:, idx); 0; 0];
        for b = 1:numel(keyBodies)
            Tb = getTransform(robot, qf, keyBodies{b});
            pts = [pts, Tb(1:3, 4)]; %#ok<AGROW>
        end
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

    % Επαναχρησιμοποίηση ενός figure για συνεχή εκτέλεση διαδοχικών κινήσεων
    if ~ishandle(60)
        figure(60);
        set(60, 'Name', 'moveL (Χώρος Εργασίας)', 'Position', [80 90 1240 650]);
    else
        figure(60);
        clf(60);
    end

    ax_q = subplot(2, 2, 2);
    plot(t, Q_traj', 'LineWidth', 1.4);
    grid on; ylabel('q (rad)');
    title('Θέσεις Αρθρώσεων q(t)');
    legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', ...
           'Location', 'eastoutside', 'FontSize', 8);

    ax_dq = subplot(2, 2, 4);
    plot(t, dQ_traj', 'LineWidth', 1.4);
    grid on; xlabel('Χρόνος t (s)'); ylabel('dq/dt (rad/s)');
    title('Ταχύτητες Αρθρώσεων (1-3 > 4 > 5-7)');
    drawnow;
    ax_dq.Position(1) = ax_q.Position(1);
    ax_dq.Position(3) = ax_q.Position(3);

    ax3d = subplot(2, 2, [1 3]);
    set(ax3d, 'Position', [0.06 0.20 0.42 0.68]);
    show(robot, [Q_traj(:, 1); 0; 0], 'Parent', ax3d, 'PreservePlot', false, 'Frames', 'off');
    hold(ax3d, 'on');

    h_line = plot3(ax3d, P_d_traj(1, :), P_d_traj(2, :), P_d_traj(3, :), ...
                   '--', 'Color', [1 0.8 0.15], 'LineWidth', 1.8);
    h_p0   = plot3(ax3d, p0(1), p0(2), p0(3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
    h_pg   = plot3(ax3d, pg(1), pg(2), pg(3), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    h_path = plot3(ax3d, P_traj(1, 1), P_traj(2, 1), P_traj(3, 1), ...
                   '-', 'Color', [0.1 0.75 1], 'LineWidth', 2.5);

    grid(ax3d, 'on');
    axis(ax3d, 'equal');
    xlim(ax3d, x_lim); ylim(ax3d, y_lim); zlim(ax3d, z_lim);
    view(ax3d, 135, 25);
    xlabel(ax3d, 'X (m)'); ylabel(ax3d, 'Y (m)'); zlabel(ax3d, 'Z (m)');
    title(ax3d, sprintf('moveL (Απόκλιση από ευθεία: %.2f mm)', max_dev * 1000));
    lgd = legend(ax3d, [h_path, h_line, h_p0, h_pg], ...
                 {'Μονοπάτι άκρου (moveL)', 'Επιθυμητή ευθεία p_d(t)', ...
                  'Αρχή p_0', 'Στόχος p_g'}, ...
                 'NumColumns', 2, 'AutoUpdate', 'off');
    lgd.Position = [0.11 0.015 0.34 0.075];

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

function S = skew(v)
    S = [  0,   -v(3),  v(2);
          v(3),   0,   -v(1);
         -v(2),  v(1),   0  ];
end
