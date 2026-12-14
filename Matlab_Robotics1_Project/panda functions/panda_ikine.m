function q_sol = panda_ikine(q0, p)
% PANDA_IKINE Αριθμητική επίλυση αντίστροφου κινηματικού θέσης για το Panda
% με μεγιστοποίηση του ύψους του αγκώνα μέσω προβολής στον μηδενοχώρο.
%   q0 : αρχική διαμόρφωση (7x1, rad)
%   p  : επιθυμητή θέση άκρου (3x1, m)

    q = q0(:);
    p_d = p(:);

    persistent robot
    if isempty(robot)
        robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
    end

    eeName = 'panda_hand';
    elbowName = 'panda_link4';

    % Όρια των 7 αρθρώσεων του Franka Emika Panda (rad)
    q_min = [-2.8973; -1.7628; -2.8973; -3.0718; -2.8973; -0.0175; -2.8973];
    q_max = [ 2.8973;  1.7628;  2.8973; -0.0698;  2.8973;  3.7525;  2.8973];

    max_iter = 2000;
    tol_p = 1e-4;
    tol_q = 1e-5;
    gamma = 0.5;
    gamma_n = 0.15;
    lambda = 1e-4;
    max_step = 0.2;

    for k = 1:max_iter
        q_full = [q; 0; 0];

        g0e = getTransform(robot, q_full, eeName);
        p_cur = g0e(1:3, 4);
        e = p_d - p_cur;
        err_norm = norm(e);

        % Μεταφορική Ιακωβιανή άκρου (γραμμές 4:6 στο MATLAB)
        J_ee = geometricJacobian(robot, q_full, eeName);
        Jp = J_ee(4:6, 1:7);

        % Δεξιός ψευδοαντίστροφος με μικρή απόσβεση (DLS)
        Jp_pinv = Jp' / (Jp * Jp' + (lambda^2) * eye(3));
        dq_task = gamma * (Jp_pinv * e);

        % Προβολή στον μηδενοχώρο για μεγιστοποίηση του z του αγκώνα
        N = eye(7) - Jp_pinv * Jp;
        J_elbow = geometricJacobian(robot, q_full, elbowName);
        grad_z = J_elbow(6, 1:7)';
        dq_null = gamma_n * (N * grad_z);

        dq = dq_task + dq_null;
        if norm(dq) > max_step
            dq = dq * (max_step / norm(dq));
        end

        q_next = min(max(q + dq, q_min), q_max);
        step_actual = norm(q_next - q);
        q = q_next;

        if (err_norm < tol_p) && (step_actual < tol_q)
            break;
        end
    end

    q_sol = q;
end
