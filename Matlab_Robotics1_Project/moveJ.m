function q_end = moveJ(q0, pg, alpha)
% MOVEJ Κίνηση στον χώρο των αρθρώσεων (joint space).
%   q0    : αρχική διαμόρφωση (7x1, rad)
%   pg    : τελική θέση άκρου (3x1, m)
%   alpha : 0 για 5-βάθμιο πολυώνυμο, 1 για παραβολική μίξη

    q0 = q0(:);
    pg = pg(:);

    persistent robot
    if isempty(robot)
        robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    end
    eeName = 'panda_hand';

    qg = panda_ikine(q0, pg);
    q_end = qg;

    T = 3.0;
    dt = 0.05;
    t = 0:dt:T;
    N = length(t);

    dq_tot = qg - q0;
    Q_traj = zeros(7, N);
    dQ_traj = zeros(7, N);

    if alpha == 0
        profile_name = '5-βάθμιο Πολυώνυμο (a = 0)';
        k0 = q0;
        k3 = ( 10 / T^3) * dq_tot;
        k4 = (-15 / T^4) * dq_tot;
        k5 = (  6 / T^5) * dq_tot;

        for i = 1:N
            ti = t(i);
            Q_traj(:, i)  = k0 + k3*ti^3 + k4*ti^4 + k5*ti^5;
            dQ_traj(:, i) = 3*k3*ti^2 + 4*k4*ti^3 + 5*k5*ti^4;
        end
    elseif alpha == 1
        profile_name = 'Παραβολική Μίξη (a = 1)';
        tb = 0.25 * T;
        ac = dq_tot / (tb * (T - tb));
        vc = ac * tb;

        for i = 1:N
            ti = t(i);
            if ti <= tb
                Q_traj(:, i)  = q0 + 0.5 * ac * ti^2;
                dQ_traj(:, i) = ac * ti;
            elseif ti <= (T - tb)
                Q_traj(:, i)  = q0 + 0.5 * ac * tb^2 + vc * (ti - tb);
                dQ_traj(:, i) = vc;
            else
                Q_traj(:, i)  = qg - 0.5 * ac * (T - ti)^2;
                dQ_traj(:, i) = ac * (T - ti);
            end
        end
    else
        error('Η παράμετρος alpha πρέπει να είναι 0 ή 1.');
    end

    % Ευθύ κινηματικό για το 3D μονοπάτι του άκρου
    P_traj = zeros(3, N);
    for i = 1:N
        g0e = getTransform(robot, [Q_traj(:, i); 0; 0], eeName);
        P_traj(:, i) = g0e(1:3, 4);
    end
    p0 = P_traj(:, 1);
    pf = P_traj(:, end);

    % Μέγιστη απόκλιση από την ευθεία p0 -> pg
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

    fprintf('\n[moveJ | %s]\n', profile_name);
    fprintf('  p0 = [%.3f, %.3f, %.3f] m -> pg = [%.3f, %.3f, %.3f] m\n', p0, pg);
    fprintf('  Τελικό σφάλμα θέσης         = %.2e m\n', norm(pg - pf));
    fprintf('  Μέγιστη απόκλιση από ευθεία = %.2f cm\n', max_dev * 100);

    % Όρια 3D αξόνων προσαρμοσμένα στο ρομπότ και στην τροχιά
    keyBodies = {'panda_link2', 'panda_link4', 'panda_link6'};
    sampleIdx = round(linspace(1, N, 5));
    pts = [[0; 0; 0], P_traj, p0, pg];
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

    figure('Name', sprintf('Μέρος 5 - moveJ (%s)', profile_name), ...
           'Position', [80 90 1240 650]);

    ax_q = subplot(2, 2, 2);
    plot(t, Q_traj', 'LineWidth', 1.4);
    grid on; ylabel('q (rad)');
    title(['Θέσεις Αρθρώσεων - ' profile_name]);
    legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', ...
           'Location', 'eastoutside', 'FontSize', 8);

    ax_dq = subplot(2, 2, 4);
    plot(t, dQ_traj', 'LineWidth', 1.4);
    grid on; xlabel('Χρόνος t (s)'); ylabel('dq/dt (rad/s)');
    title('Ταχύτητες Αρθρώσεων');
    drawnow;
    ax_dq.Position(1) = ax_q.Position(1);
    ax_dq.Position(3) = ax_q.Position(3);

    ax3d = subplot(2, 2, [1 3]);
    set(ax3d, 'Position', [0.06 0.20 0.42 0.68]);
    show(robot, [Q_traj(:, 1); 0; 0], 'Parent', ax3d, 'PreservePlot', false, 'Frames', 'off');
    hold(ax3d, 'on');

    h_line = plot3(ax3d, [p0(1) pg(1)], [p0(2) pg(2)], [p0(3) pg(3)], ...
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
    title(ax3d, sprintf('moveJ (Απόκλιση από ευθεία: %.1f cm)', max_dev * 100));
    lgd = legend(ax3d, [h_path, h_line, h_p0, h_pg], ...
                 {'Μονοπάτι άκρου (moveJ)', 'Ευθεία p_0 \rightarrow p_g', ...
                  'Αρχή p_0', 'Στόχος p_g'}, ...
                 'NumColumns', 2, 'AutoUpdate', 'off');
    lgd.Position = [0.11 0.015 0.34 0.075];

    for i = 1:N
        show(robot, [Q_traj(:, i); 0; 0], 'Parent', ax3d, ...
             'PreservePlot', false, 'Frames', 'off');
        set(h_path, 'XData', P_traj(1, 1:i), ...
                    'YData', P_traj(2, 1:i), ...
                    'ZData', P_traj(3, 1:i));
        drawnow;
    end
    hold(ax3d, 'off');
end
