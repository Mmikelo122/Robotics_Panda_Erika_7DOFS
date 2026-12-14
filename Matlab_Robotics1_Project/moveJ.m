function q_end = moveJ(q0, pg, alpha)
% MOVEJ Κίνηση στον χώρο των αρθρώσεων (Joint Space) με:
%   alpha = 0 : 5-βάθμιο πολυώνυμο (μηδενικές αρχικές/τελικές ταχύτητες & επιταχύνσεις)
%   alpha = 1 : Παραβολική μίξη (τραπεζοειδές προφίλ ταχύτητας)
%
% Είσοδοι:
%   q0    : Αρχική διαμόρφωση αρθρώσεων (7x1 σε rad)
%   pg    : Επιθυμητή τελική θέση άκρου (3x1 σε m)
%   alpha : 0 ή 1
%
% Έξοδος (προαιρετική):
%   q_end : Τελική διαμόρφωση qg (7x1 σε rad)

    q0 = q0(:);
    pg = pg(:);

    % 1. Φόρτωση μοντέλου Panda
    persistent robot
    if isempty(robot)
        robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    end
    eeName = 'panda_hand';

    % 2. Εύρεση τελικής διαμόρφωσης qg μέσω της panda_ikine (Ζητούμενο 3)
    qg = panda_ikine(q0, pg);
    q_end = qg;

    % 3. Χρόνος κίνησης T και χρονικό βήμα dt
    T  = 3.0;
    dt = 0.05;
    t  = 0:dt:T;
    N  = length(t);

    dq_tot  = qg - q0;
    Q_traj  = zeros(7, N);
    dQ_traj = zeros(7, N); % Έξτρα για επαλήθευση προφίλ ταχύτητας

    % 4. Υπολογισμός τροχιάς q(t) και ταχύτητας dq/dt στον χώρο αρθρώσεων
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
        tb = 0.25 * T;                   % Χρόνος μίξης (tb < T/2)
        ac = dq_tot / (tb * (T - tb));   % Σταθερά επιτάχυνσης/επιβράδυνσης
        vc = ac * tb;                    % Ταχύτητα πλεύσης (γραμμικό τμήμα)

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
        error('Η παράμετρος alpha πρέπει να είναι 0 (5-βάθμιο) ή 1 (παραβολική μίξη).');
    end

    % 5. Ευθύ κινηματικό για το 3D μονοπάτι του άκρου
    P_traj = zeros(3, N);
    for i = 1:N
        g0e = getTransform(robot, [Q_traj(:, i); 0; 0], eeName);
        P_traj(:, i) = g0e(1:3, 4);
    end
    p0 = P_traj(:, 1);
    pf = P_traj(:, end);

    % Μέγιστη απόκλιση από την ιδανική ευθεία p0 -> pg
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

    fprintf('\n[moveJ | %s]\n', profile_name);
    fprintf('  p0 = [%.3f, %.3f, %.3f] m -> pg = [%.3f, %.3f, %.3f] m\n', p0, pg);
    fprintf('  Τελικό σφάλμα θέσης         = %.2e m\n', norm(pg - pf));
    fprintf('  Μέγιστη απόκλιση από ευθεία = %.2f cm\n', max_dev * 100);

    % 6. Γραφήματα: Αριστερά 3D animation | Δεξιά q(t) και dq/dt
    figure('Name', sprintf('Part 5 - moveJ (%s)', profile_name), ...
           'Position', [80 100 1200 600]);

    subplot(2, 2, 2);
    plot(t, Q_traj', 'LineWidth', 1.4);
    grid on; ylabel('q (rad)');
    title(['Θέσεις Αρθρώσεων - ' profile_name]);
    legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7', ...
           'Location', 'eastoutside', 'FontSize', 7);

    subplot(2, 2, 4);
    plot(t, dQ_traj', 'LineWidth', 1.4);
    grid on; xlabel('Χρόνος t (s)'); ylabel('dq/dt (rad/s)');
    title('Ταχύτητες Αρθρώσεων (Επαλήθευση)');

    % 3D animation & χάραξη μονοπατιού σε πραγματικό χρόνο
    ax3d = subplot(2, 2, [1 3]);
    show(robot, [Q_traj(:, 1); 0; 0], 'Parent', ax3d, 'PreservePlot', false, 'Frames', 'off');
    hold(ax3d, 'on');

    h_line = plot3(ax3d, [p0(1) pg(1)], [p0(2) pg(2)], [p0(3) pg(3)], 'y--', 'LineWidth', 1.8);
    h_p0   = plot3(ax3d, p0(1), p0(2), p0(3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
    h_pg   = plot3(ax3d, pg(1), pg(2), pg(3), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    h_path = plot3(ax3d, P_traj(1, 1), P_traj(2, 1), P_traj(3, 1), 'b-', 'LineWidth', 2.5);

    legend(ax3d, [h_path, h_line, h_p0, h_pg], ...
        {'Μονοπάτι Άκρου (moveJ)', 'Ευθεία p_0 \rightarrow p_g', ...
        'Αρχή p_0', 'Στόχος p_g'}, ...
        'Location', 'southeast', 'AutoUpdate', 'off');

    grid(ax3d, 'on');
    axis(ax3d, 'equal');
    xlim(ax3d, [-0.9 0.9]); ylim(ax3d, [-0.9 0.9]); zlim(ax3d, [-0.1 1.2]);
    view(ax3d, 135, 25);
    xlabel(ax3d, 'X (m)'); ylabel(ax3d, 'Y (m)'); zlabel(ax3d, 'Z (m)');
    title(ax3d, sprintf('moveJ (Απόκλιση από ευθεία: %.1f cm)', max_dev * 100));
    legend(ax3d, [h_path, h_line, h_p0, h_pg], ...
           {'Μονοπάτι Άκρου (moveJ)', 'Ευθεία p_0 \rightarrow p_g', ...
            'Αρχή p_0', 'Στόχος p_g'}, 'Location', 'northwest');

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