function Q = ro2qu(R)
% RO2QU Μετατροπή πίνακα στροφής R (3x3) σε μοναδιαίο quaternion Q (4x1).
%   Q = [eta; ex; ey; ez]

    cos_th = min(max((trace(R) - 1) / 2, -1), 1);
    theta = acos(cos_th);

    if abs(theta) < 1e-6
        Q = [1; 0; 0; 0];
    elseif abs(theta - pi) < 1e-6
        % Στροφή 180 deg: εξαγωγή άξονα k από τον B = 0.5*(R + I) = k*k'
        B = 0.5 * (R + eye(3));
        [~, idx] = max(vecnorm(B));
        k = B(:, idx) / norm(B(:, idx));
        Q = [0; k];
    else
        k = (1 / (2 * sin(theta))) * [R(3, 2) - R(2, 3);
                                      R(1, 3) - R(3, 1);
                                      R(2, 1) - R(1, 2)];
        Q = [cos(theta / 2); k * sin(theta / 2)];
    end

    Q = Q / norm(Q);
end
