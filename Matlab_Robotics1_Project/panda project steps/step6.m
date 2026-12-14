%% Μέρος 6: Δοκιμή moveL(q0, pg, Qg) στον χώρο εργασίας
fprintf('\n=== Μέρος 6: Ευθύγραμμη Κίνηση στον Χώρο Εργασίας (moveL) ===\n');

if ~isfile('part1_data.mat')
    step1;
end
load('part1_data.mat', 'robot');

q0 = [0; -pi/4; 0; -3*pi/4; 0; pi/2; pi/4];

g0 = getTransform(robot, [q0; 0; 0], 'panda_hand');
p0 = g0(1:3, 4);
R0 = g0(1:3, 1:3);

% Δοκιμή 1: ευθύγραμμη μετατόπιση με στροφή 45 deg γύρω από z
pg_1 = [0.45; 0.25; 0.45];
Rz45 = [cos(pi/4), -sin(pi/4), 0;
        sin(pi/4),  cos(pi/4), 0;
        0,          0,         1];
Rg_1 = Rz45 * R0;
Qg_1 = ro2qu(Rg_1);

fprintf('\n--- Δοκιμή 1: Μετατόπιση + Στροφή 45 deg ---');
q_end_1 = moveL(q0, pg_1, Qg_1);

% Δοκιμή 2: ευθύγραμμη μετατόπιση με σταθερό προσανατολισμό
pg_2 = [0.45; -0.25; 0.35];
Qg_2 = Qg_1;

fprintf('\n--- Δοκιμή 2: Ευθύγραμμη μετατόπιση με σταθερό προσανατολισμό ---');
q_end_2 = moveL(q_end_1, pg_2, Qg_2);

save('part6_data.mat', 'q0', 'pg_1', 'Qg_1', 'q_end_1', 'pg_2', 'Qg_2', 'q_end_2');
fprintf('\nΑποθηκεύτηκαν τα δεδομένα του Μέρους 6 στο part6_data.mat.\n');
