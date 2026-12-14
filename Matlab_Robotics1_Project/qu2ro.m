function R = qu2ro(Q)
% QU2RO Μετατροπή μοναδιαίου quaternion Q (4x1) σε πίνακα στροφής R (3x3).
%   Q = [eta; ex; ey; ez]

    Q = Q(:);
    nQ = norm(Q);
    if nQ < 1e-12
        error('Μη έγκυρο quaternion: μηδενικό μέτρο.');
    end
    Q = Q / nQ;

    eta = min(max(Q(1), -1), 1);
    epsilon = Q(2:4);

    theta = 2 * acos(eta);
    s_half = sin(theta / 2);

    if abs(s_half) < 1e-6 || norm(epsilon) < 1e-6
        R = eye(3);
    elseif abs(eta) < 1e-6
        % Στροφή 180 deg
        k = epsilon / norm(epsilon);
        S_k = skew(k);
        R = eye(3) + 2 * (S_k * S_k);
    else
        % Γενική στροφή (τύπος Rodrigues)
        k = epsilon / s_half;
        k = k / norm(k);
        S_k = skew(k);
        R = eye(3) + sin(theta) * S_k + (1 - cos(theta)) * (S_k * S_k);
    end
end

function S = skew(v)
    S = [  0,   -v(3),  v(2);
          v(3),   0,   -v(1);
         -v(2),  v(1),   0  ];
end
