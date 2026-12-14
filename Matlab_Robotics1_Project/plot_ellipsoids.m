function plot_ellipsoids(p)
% PLOT_ELLIPSOIDS Εμφανίζει το ρομπότ Franka Emika Panda με το άκρο του
% στην επιθυμητή θέση p (3x1) μαζί με τα ημιδιαφανή ελλειψοειδή
% δυνατότητας χειρισμού ταχύτητας (μπλε) και δύναμης (κόκκινο).
%
% Είσοδος:
%   p : Επιθυμητή θέση άκρου στον χώρο εργασίας (3x1 σε m)

    % Μετατροπή εισόδου σε διάνυσμα-στήλη (3x1)
    p_d = p(:);

    % 1. Φόρτωση μοντέλου Panda (persistent ώστε να φορτώνεται μία φορά)
    persistent robot
    if isempty(robot)
        robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    end

    eeName = 'panda_hand'; % Ίδιο όνομα πλαισίου άκρου με τα step2 & step3

    % 2. Εύρεση διαμόρφωσης q μέσω της panda_ikine(q0, p) από το Βήμα 3
    q0    = [0; -pi/4; 0; -3*pi/4; 0; pi/2; pi/4]; % Αρχική εκτίμηση (7x1)
    q_sol = panda_ikine(q0, p);
    q_full = [q_sol; 0; 0]; % Προσθήκη 2 μηδενικών για τα δάχτυλα (9x1)

    % Επαλήθευση πραγματικής θέσης άκρου μέσω ευθέως κινηματικού
    g0e   = getTransform(robot, q_full, eeName);
    p_cur = g0e(1:3, 4);

    % 3. Υπολογισμός Μεταφορικής Ιακωβιανής Jp (3x7)
    % Γραμμές 4:6 = γραμμική ταχύτητα (vx, vy, vz), στήλες 1:7 = αρθρώσεις βραχίονα
    J_ee = geometricJacobian(robot, q_full, eeName);
    Jp   = J_ee(4:6, 1:7);

    % 4. Υπολογισμός πίνακα M = Jp * Jp' (3x3), ιδιοτιμών και ιδιοδιανυσμάτων
    M = Jp * Jp';
    [U, D] = eig(M);

    % Ταξινόμηση ιδιοτιμών σε φθίνουσα σειρά (λ1 >= λ2 >= λ3) για καθαρή εκτύπωση
    [lambda, idx] = sort(diag(D), 'descend');
    U = U(:, idx);

    % Ασφάλεια έναντι μηδενικών/αρνητικών αριθμητικών ιδιοτιμών κοντά σε singularity
    lambda = max(lambda, 1e-6);

    % Ακτίνες (ημιάξονες) ελλειψοειδών:
    % - Ταχύτητας: r_v = sqrt(λ_i)   (από v^T * (Jp*Jp')^(-1) * v = 1)
    % - Δύναμης:   r_f = 1/sqrt(λ_i) (από F^T * (Jp*Jp') * F = 1)
    r_v = sqrt(lambda);
    r_f = 1 ./ sqrt(lambda);

    % Δείκτης δυνατότητας χειρισμού (ανάλογος όγκου ελλειψοειδούς ταχύτητας)
    w_manip = sqrt(det(M));

    % Εκτύπωση βασικών μεγεθών στο Command Window (χρήσιμο για την αναφορά)
    fprintf('\n--- Ελλειψοειδή στη θέση p = [%.3f, %.3f, %.3f] m ---\n', p_cur);
    fprintf('Ακτίνες ταχύτητας (r_v = sqrt(λ))  : [%.3f, %.3f, %.3f]\n', r_v);
    fprintf('Ακτίνες δύναμης   (r_f = 1/sqrt(λ)): [%.3f, %.3f, %.3f]\n', r_f);
    fprintf('Δείκτης χειρισμού sqrt(det(Jp*Jp^T)): %.4f\n', w_manip);

    % 5. Δημιουργία μοναδιαίας σφαίρας (x^2 + y^2 + z^2 = 1)
    n_grid = 30;
    [Xs, Ys, Zs] = sphere(n_grid);
    S_pts = [Xs(:)'; Ys(:)'; Zs(:)']; % Πίνακας 3 x N με όλα τα σημεία της σφαίρας

    % 6. Κλιμάκωση (scaling) για καθαρή απεικόνιση πάνω στο μέγεθος του Panda
    % Σταθεροί συντελεστές ώστε να διατηρείται η σχετική σύγκριση μεταξύ θέσεων
    scale_v = 0.25;  % Κλίμακα ελλειψοειδούς ταχύτητας
    scale_f = 0.05;  % Κλίμακα ελλειψοειδούς δύναμης

    % Όριο ασφαλείας μόνο για το plot αν το r_f απειριστεί πολύ κοντά σε singularity
    r_f_plot = min(r_f, 4.0);

    % Μετασχηματισμός σφαίρας -> Ελλειψοειδές: x = U * diag(scale * r) * s + p_cur
    % (1) Ελλειψοειδές Ταχύτητας
    V_pts = U * (diag(scale_v * r_v) * S_pts) + p_cur;
    Xv = reshape(V_pts(1, :), size(Xs));
    Yv = reshape(V_pts(2, :), size(Ys));
    Zv = reshape(V_pts(3, :), size(Zs));

    % (2) Ελλειψοειδές Δύναμης
    F_pts = U * (diag(scale_f * r_f_plot) * S_pts) + p_cur;
    Xf = reshape(F_pts(1, :), size(Xs));
    Yf = reshape(F_pts(2, :), size(Ys));
    Zf = reshape(F_pts(3, :), size(Zs));

    % 7. Οπτικοποίηση ρομπότ και ελλειψοειδών με μερική διαφάνεια
    figure('Name', sprintf('Part 4 - Ελλειψοειδή στη θέση [%.2f, %.2f, %.2f]', p_cur), ...
           'Position', [150 100 850 650]);

    % Εμφάνιση του ρομπότ στη διαμόρφωση q_sol
    show(robot, q_full, 'PreservePlot', false, 'Frames', 'off');
    hold on;

    % Σχεδίαση ελλειψοειδούς ταχύτητας (Μπλε, ημιδιαφανές)
    h_vel = surf(Xv, Yv, Zv, ...
        'FaceColor', [0.1 0.45 0.9], ...
        'EdgeColor', [0.05 0.25 0.6], ...
        'EdgeAlpha', 0.25, ...
        'FaceAlpha', 0.35);

    % Σχεδίαση ελλειψοειδούς δύναμης (Κόκκινο/Πορτοκαλί, ημιδιαφανές)
    h_force = surf(Xf, Yf, Zf, ...
        'FaceColor', [0.9 0.2 0.15], ...
        'EdgeColor', [0.6 0.1 0.05], ...
        'EdgeAlpha', 0.25, ...
        'FaceAlpha', 0.35);

    % Σημείο άκρου (κέντρο των δύο ελλειψοειδών)
    h_pt = plot3(p_cur(1), p_cur(2), p_cur(3), 'ko', ...
        'MarkerSize', 8, 'MarkerFaceColor', 'y');

    % Αισθητικές ρυθμίσεις 3D γραφήματος
    axis equal;
    grid on;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title(sprintf('Ελλειψοειδή Ταχύτητας & Δύναμης | p = [%.2f, %.2f, %.2f] m | w = %.3f', ...
          p_cur(1), p_cur(2), p_cur(3), w_manip));
    legend([h_vel, h_force, h_pt], ...
           {'Ελλειψοειδές Ταχύτητας (Μπλε)', ...
            'Ελλειψοειδές Δύναμης (Κόκκινο)', ...
            'Θέση Άκρου p'}, ...
           'Location', 'northeast');
    view(135, 25);
    camlight headlight;
    lighting gouraud;
    hold off;
end

