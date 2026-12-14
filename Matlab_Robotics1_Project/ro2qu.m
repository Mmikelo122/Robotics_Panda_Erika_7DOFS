function Q = ro2qu(R)
% Trace and rotation angle theta (Lecture 2, Slide 15)
tr = R(1,1) + R(2,2) + R(3,3);
theta = real(acos((tr - 1) / 2));

if abs(theta) < 1e-6
    % Zero rotation case (theta = 0) -> Slide 23 & 25
    Q = [1; 0; 0; 0];

elseif abs(theta - pi) < 1e-6
    % 180 degrees rotation case (theta = pi) -> Slide 14
    eta = 0;
    kx = sqrt(max((R(1,1) + 1) / 2, 0));
    ky = sqrt(max((R(2,2) + 1) / 2, 0));
    kz = sqrt(max((R(3,3) + 1) / 2, 0));
    Q = [eta; kx; ky; kz];

else
    % Normal case (0 < theta < pi) -> Slides 15 & 23
    k = (1 / (2 * sin(theta))) * [R(3,2) - R(2,3);
        R(1,3) - R(3,1);
        R(2,1) - R(1,2)];
    eta = cos(theta / 2);
    epsilon = k * sin(theta / 2);
    Q = [eta; epsilon];
end
end
