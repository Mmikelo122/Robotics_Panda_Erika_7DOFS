%% Μέρος 1: Ορισμός ρομπότ Panda και εμφάνιση 3 τυχαίων διαμορφώσεων
fprintf('\n=== Μέρος 1: 3 Τυχαίες Διαμορφώσεις ===\n');

robot = loadrobot("frankaEmikaPanda", "DataFormat", "column");
rng(10);

% Ανάγνωση φυσικών ορίων των 7 αρθρώσεων του βραχίονα με περιθώριο ασφαλείας
q_min = zeros(7, 1);
q_max = zeros(7, 1);
for i = 1:7
    lims = robot.Bodies{i}.Joint.PositionLimits;
    q_min(i) = lims(1);
    q_max(i) = lims(2);
end
margin = 0.15;
q_lo = q_min + margin * (q_max - q_min);
q_hi = q_max - margin * (q_max - q_min);

Q_rand = zeros(7, 3);

figure('Name', 'Μέρος 1 - 3 Τυχαίες Διαμορφώσεις', 'Position', [60 140 1350 480]);

for k = 1:3
    q_7dof = q_lo + (q_hi - q_lo) .* rand(7, 1);
    Q_rand(:, k) = q_7dof;

    fprintf('\nΔιαμόρφωση q%d (rad):\n', k);
    disp(q_7dof');

    % Προσθήκη 2 μηδενικών για τις αρθρώσεις των δακτύλων (σύνολο 9 αρθρώσεις)
    q_full = [q_7dof; 0; 0];

    subplot(1, 3, k);
    show(robot, q_full, 'PreservePlot', false, 'Frames', 'off');
    axis equal;
    xlim([-0.65 0.65]); ylim([-0.65 0.65]); zlim([-0.05 1.15]);
    view(135, 25);
    grid on;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title(sprintf('Διαμόρφωση q_%d', k));
end

q1 = Q_rand(:, 1);
q2 = Q_rand(:, 2);
q3 = Q_rand(:, 3);

save('part1_data.mat', 'robot', 'Q_rand', 'q1', 'q2', 'q3');
fprintf('\nΑποθηκεύτηκαν τα δεδομένα του Μέρους 1 στο part1_data.mat.\n');
