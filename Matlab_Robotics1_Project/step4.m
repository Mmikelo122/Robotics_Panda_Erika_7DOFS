%% PART 4: Εμφάνιση Ελλειψοειδών Δυνατότητας Χειρισμού (plot_ellipsoids)
fprintf('\n================== RUNNING PART 4 ==================\n');

% 1η Δοκιμή: Άνετη θέση στο εσωτερικό του χώρου εργασίας (μακριά από singularity)
p_interior = [0.40; 0.00; 0.50];
plot_ellipsoids(p_interior);

% 2η Δοκιμή: Τεντωμένη θέση κοντά στο όριο του χώρου εργασίας (κοντά σε singularity)
% Εδώ το μπλε ελλειψοειδές (ταχύτητα) θα "πλακώσει" κατά μήκος του βραχίονα,
% ενώ το κόκκινο (δύναμη) θα επιμηκυνθεί έντονα προς την ίδια κατεύθυνση.
p_boundary = [0.75; 0.00; 0.45];
plot_ellipsoids(p_boundary);

% (Προαιρετικά) Δοκιμή σε μία από τις θέσεις του Part 2 αν υπάρχει το part2_data.mat
if isfile('part2_data.mat')
    data2 = load('part2_data.mat');
    if isfield(data2, 'P_rand')
        plot_ellipsoids(data2.P_rand(:, 1));
    end
end
