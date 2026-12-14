function R = qu2ro(Q)
% QU2RO Μετατροπή μοναδιαίου quaternion Q = [eta; eps_x; eps_y; eps_z] (4x1)
% σε πίνακα στροφής R (3x3) μέσω άξονα-γωνίας (k, theta) και τύπου Rodrigues.
% Καλύπτει όλες τις περιπτώσεις: theta = 0, theta = 2*pi, theta = pi και γενική.

Q = Q(:);

% 1. Έλεγχος & κανονικοποίηση ώστε ||Q|| = 1
nQ = norm(Q);
if nQ < 1e-12
    error('Μη έγκυρο quaternion: μηδενικό μέτρο.');
end
Q = Q / nQ;

% Εξαγωγή βαθμωτού (eta) και διανυσματικού μέρους (epsilon)
eta     = min(max(Q(1), -1), 1); % Περιορισμός σε [-1, 1] για ασφαλές acos
epsilon = Q(2:4);

% 2. Υπολογισμός γωνίας theta σε [0, 2*pi]
theta  = 2 * acos(eta);
s_half = sin(theta / 2);

% 3. Διάκριση όλων των περιπτώσεων
if abs(s_half) < 1e-6 || norm(epsilon) < 1e-6
    % Περίπτωση 1: theta = 0 (Q = [1 0 0 0]') ή theta = 2*pi (Q = [-1 0 0 0]')
    R = eye(3);

elseif abs(eta) < 1e-6
    % Περίπτωση 2: Στροφή 180° (theta = pi -> sin(pi)=0, cos(pi)=-1)
    k   = epsilon / norm(epsilon);
    S_k = skew(k);
    R   = eye(3) + 2 * (S_k * S_k);

else
    % Περίπτωση 3: Γενική στροφή (0 < theta < 2*pi, theta ~= pi)
    k   = epsilon / s_half;
    k   = k / norm(k);
    S_k = skew(k);
    R   = eye(3) + sin(theta) * S_k + (1 - cos(theta)) * (S_k * S_k);
end
end

% --- Τοπική βοηθητική συνάρτηση: Αντισυμμετρικός πίνακας S(k) ---
function S = skew(v)
S = [  0,   -v(3),  v(2);
    v(3),   0,   -v(1);
    -v(2),  v(1),   0  ];
end