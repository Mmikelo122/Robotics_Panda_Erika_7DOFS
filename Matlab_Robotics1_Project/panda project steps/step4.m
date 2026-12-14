%% Μέρος 4: Ελλειψοειδή δυνατότητας χειρισμού (plot_ellipsoids)
fprintf('\n=== Μέρος 4: Ελλειψοειδή Ταχύτητας & Δύναμης ===\n');

% Εσωτερική θέση χώρου εργασίας
p_interior = [0.40; 0.00; 0.50];
plot_ellipsoids(p_interior);

% Θέση κοντά στο όριο του χώρου εργασίας (κοντά σε ιδιάζουσα διαμόρφωση)
p_boundary = [0.75; 0.00; 0.45];
plot_ellipsoids(p_boundary);

% Επιπλέον έλεγχος σε θέση από το Μέρος 2
if isfile('part2_data.mat')
    data2 = load('part2_data.mat');
    if isfield(data2, 'P_rand')
        plot_ellipsoids(data2.P_rand(:, 1));
    end
end
