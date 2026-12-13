function q_sol = panda_ikine(q0, p)
% PANDA_IKINE Αριθμητική επίλυση αντίστροφου κινηματικού προβλήματος θέσης
% για το ρομπότ 7 βαθμών ελευθερίας Franka Emika Panda, με ταυτόχρονη
% μεγιστοποίηση του ύψους του αγκώνα μέσω προβολής στον μηδενοχώρο.
%
% Είσοδοι:
%   q0    : Αρχική διαμόρφωση αρθρώσεων (7x1 σε rad)
%   p     : Επιθυμητή θέση του άκρου στον χώρο εργασίας (3x1 σε m)
%
% Έξοδος:
%   q_sol : Τελική διαμόρφωση αρθρώσεων (7x1 σε rad)

% Μετατροπή εισόδων σε διανύσματα-στήλες (7x1 και 3x1)
q   = q0(:);
p_d = p(:);

% Φόρτωση του μοντέλου Panda (persistent ώστε να φορτώνεται μόνο μία φορά)
persistent robot
if isempty(robot)
    robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
end

% Ονόματα πλαισίων στο μοντέλο του Robotic Systems Toolbox
eeName    = 'panda_hand';   % Πλαίσιο άκρου (ίδιο με το step2.m)
elbowName = 'panda_link4';  % Πλαίσιο αγκώνα (4η άρθρωση του Panda)

% Φυσικά όρια των 7 αρθρώσεων του Franka Emika Panda (σε rad)
q_min = [-2.8973; -1.7628; -2.8973; -3.0718; -2.8973; -0.0175; -2.8973];
q_max = [ 2.8973;  1.7628;  2.8973; -0.0698;  2.8973;  3.7525;  2.8973];

% Παράμετροι επαναληπτικού αλγορίθμου (Newton-Raphson + Μηδενοχώρος)
max_iter = 2000;    % Μέγιστος αριθμός επαναλήψεων
tol_p    = 1e-4;    % Ανοχή σφάλματος θέσης άκρου (0.1 mm)
tol_q    = 1e-5;    % Ανοχή μεταβολής αρθρώσεων (σταθεροποίηση αγκώνα)
gamma    = 0.5;     % Βήμα σύγκλισης κύριας εργασίας (θέση άκρου)
gamma_n  = 0.15;    % Βήμα στον μηδενοχώρο (ανύψωση αγκώνα)
lambda   = 1e-4;    % Μικρή απόσβεση (DLS) για ευστάθεια κοντά σε ιδιάζουσες θέσεις
max_step = 0.2;     % Μέγιστη επιτρεπτή μεταβολή αρθρώσεων ανά βήμα (rad)

% Κύριος επαναληπτικός βρόχος
for k = 1:max_iter
    % Συμπλήρωση των 2 αρθρώσεων των δακτύλων με 0 (το μοντέλο έχει 9 αρθρώσεις)
    q_full = [q; 0; 0];

    % 1. Ευθύ κινηματικό f(q) μέσω getTransform -> τρέχουσα θέση άκρου (3x1)
    g0e   = getTransform(robot, q_full, eeName);
    p_cur = g0e(1:3, 4);

    % 2. Σφάλμα θέσης: e = p_d - f(q)
    e = p_d - p_cur;
    err_norm = norm(e);

    % 3. Υπολογισμός Μεταφορικής Ιακωβιανής άκρου Jp (3x7)
    % ΠΡΟΣΟΧΗ: Στο MATLAB οι γραμμές 1:3 είναι η γωνιακή (ω) και 4:6 η γραμμική (v)
    J_ee = geometricJacobian(robot, q_full, eeName);
    Jp   = J_ee(4:6, 1:7);

    % 4. Δεξιός ψευδοαντίστροφος με ελάχιστη απόσβεση: Jp^+ = Jp' * (Jp*Jp' + λ^2*I)^(-1)
    Jp_pinv = Jp' / (Jp * Jp' + (lambda^2) * eye(3));

    % 5. Όρος κύριας εργασίας (Newton-Raphson στον χώρο εργασίας)
    % (Εναλλακτικά, για απλό Gradient Descent θα ήταν: dq_task = gamma * (Jp' * e);)
    dq_task = gamma * (Jp_pinv * e);

    % 6. Δευτερεύων όρος στον μηδενοχώρο για μεγιστοποίηση του ύψους z του αγκώνα
    % Πίνακας προβολής στον μηδενοχώρο: N = I_7 - Jp^+ * Jp (7x7)
    N = eye(7) - Jp_pinv * Jp;

    % Κλίση του ύψους z του αγκώνα ως προς q:
    % Είναι ακριβώς η 6η γραμμή της geometricJacobian του πλαισίου panda_link4
    J_elbow = geometricJacobian(robot, q_full, elbowName);
    grad_z  = J_elbow(6, 1:7)';   % Διάνυσμα-στήλη (7x1)

    % Ανάβαση κλίσης (gradient ascent) φιλτραρισμένη από τον μηδενοχώρο
    dq_null = gamma_n * (N * grad_z);

    % 7. Συνολική ενημέρωση αρθρώσεων (με περιορισμό βήματος και φυσικών ορίων)
    dq = dq_task + dq_null;
    if norm(dq) > max_step
        dq = dq * (max_step / norm(dq));
    end

    q_next = min(max(q + dq, q_min), q_max);
    step_actual = norm(q_next - q);
    q = q_next;

    % 8. Συνθήκη τερματισμού: μηδενικό σφάλμα θέσης ΚΑΙ σταθεροποίηση αγκώνα
    if (err_norm < tol_p) && (step_actual < tol_q)
        break;
    end
end

% Επιστροφή τελικής διαμόρφωσης (7x1)
q_sol = q;
end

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