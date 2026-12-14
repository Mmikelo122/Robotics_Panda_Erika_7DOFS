function plot_ellipsoids(p)
% PLOT_ELLIPSOIDS Εμφανίζει το Panda στη θέση p (3x1) μαζί με τα
% ελλειψοειδή δυνατότητας χειρισμού ταχύτητας και δύναμης.

    p_d = p(:);

    persistent robot
    if isempty(robot)
        robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    end

    eeName = 'panda_hand';

    q0 = [0; -pi/4; 0; -3*pi/4; 0; pi/2; pi/4];
    q_sol = panda_ikine(q0, p_d);
    q_full = [q_sol; 0; 0];

    g0e = getTransform(robot, q_full, eeName);
    p_cur = g0e(1:3, 4);

    % Μεταφορική Ιακωβιανή Jp (3x7) και πίνακας M = Jp*Jp'
    J_ee = geometricJacobian(robot, q_full, eeName);
    Jp = J_ee(4:6, 1:7);

    M = Jp * Jp';
    [U, D] = eig(M);
    [lambda, idx] = sort(diag(D), 'descend');
    U = U(:, idx);
    lambda = max(lambda, 1e-6);

    r_v = sqrt(lambda);
    r_f = 1 ./ sqrt(lambda);
    w_manip = sqrt(det(M));

    fprintf('\n--- Ελλειψοειδή στη θέση p = [%.3f, %.3f, %.3f] m ---\n', p_cur);
    fprintf('Ακτίνες ταχύτητας (r_v)        : [%.3f, %.3f, %.3f]\n', r_v);
    fprintf('Ακτίνες δύναμης   (r_f)        : [%.3f, %.3f, %.3f]\n', r_f);
    fprintf('Δείκτης χειρισμού sqrt(det(M)) : %.4f\n', w_manip);

    % Κατασκευή ελλειψοειδών από μοναδιαία σφαίρα
    [Xs, Ys, Zs] = sphere(30);
    S_pts = [Xs(:)'; Ys(:)'; Zs(:)'];

    scale_v = 0.25;
    scale_f = 0.05;
    r_f_plot = min(r_f, 4.0);

    V_pts = U * (diag(scale_v * r_v) * S_pts) + p_cur;
    Xv = reshape(V_pts(1, :), size(Xs));
    Yv = reshape(V_pts(2, :), size(Ys));
    Zv = reshape(V_pts(3, :), size(Zs));

    F_pts = U * (diag(scale_f * r_f_plot) * S_pts) + p_cur;
    Xf = reshape(F_pts(1, :), size(Xs));
    Yf = reshape(F_pts(2, :), size(Ys));
    Zf = reshape(F_pts(3, :), size(Zs));

    % Υπολογισμός ορίων αξόνων ώστε να φαίνονται καθαρά το ρομπότ και τα ελλειψοειδή
    keyBodies = {'panda_link2', 'panda_link4', 'panda_link6', eeName};
    pts = [0; 0; 0];
    for b = 1:numel(keyBodies)
        Tb = getTransform(robot, q_full, keyBodies{b});
        pts = [pts, Tb(1:3, 4)]; %#ok<AGROW>
    end
    pts = [pts, V_pts, F_pts];
    pad = 0.14;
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

    figure('Name', sprintf('Μέρος 4 - Ελλειψοειδή [%.2f, %.2f, %.2f]', p_cur), ...
           'Position', [120 80 960 700]);

    show(robot, q_full, 'PreservePlot', false, 'Frames', 'off');
    hold on;

    h_vel = surf(Xv, Yv, Zv, ...
        'FaceColor', [0.1 0.45 0.9], ...
        'EdgeColor', [0.05 0.25 0.6], ...
        'EdgeAlpha', 0.25, ...
        'FaceAlpha', 0.35);

    h_force = surf(Xf, Yf, Zf, ...
        'FaceColor', [0.9 0.2 0.15], ...
        'EdgeColor', [0.6 0.1 0.05], ...
        'EdgeAlpha', 0.25, ...
        'FaceAlpha', 0.35);

    h_pt = plot3(p_cur(1), p_cur(2), p_cur(3), 'ko', ...
        'MarkerSize', 8, 'MarkerFaceColor', 'y');

    axis equal;
    xlim(x_lim); ylim(y_lim); zlim(z_lim);
    set(gca, 'Position', [0.10 0.14 0.80 0.74]);
    grid on;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title(sprintf('Ελλειψοειδή Ταχύτητας & Δύναμης | p = [%.2f, %.2f, %.2f] m | w = %.3f', ...
          p_cur(1), p_cur(2), p_cur(3), w_manip));
    legend([h_vel, h_force, h_pt], ...
           {'Ταχύτητας', 'Δύναμης', 'Θέση άκρου p'}, ...
           'Location', 'northeast');

    if p_cur(1) >= 0
        view(135, 25);
    else
        view(-45, 25);
    end
    camlight headlight;
    lighting gouraud;
    hold off;
end
