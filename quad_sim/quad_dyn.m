function dx = quad_dyn(~, x, U, Omega, P)
% Derivee des 12 etats.
% x = [u v w p q r X Y Z phi theta psi]'
% U = [U1 U2 U3 U4]'
% Axes : x devant, y a gauche, z en haut.
    u = x(1);  v = x(2);  w = x(3);
    p = x(4);  q = x(5);  r = x(6);
    phi = x(10);  theta = x(11);  psi = x(12);

    sphi = sin(phi);    cphi = cos(phi);
    sth  = sin(theta);  cth  = cos(theta);
    spsi = sin(psi);    cpsi = cos(psi);

    dx = zeros(12,1);

    % --- 1. Translation, repere drone (Newton) ---
    dx(1) = r*v - q*w + P.g*sth;
    dx(2) = p*w - r*u - P.g*cth*sphi;
    dx(3) = q*u - p*v - P.g*cth*cphi + U(1)/P.m;

    % --- 2. Rotation, repere drone (Euler + gyroscopique) ---
    dx(4) = ((P.Iy - P.Iz)*q*r - P.Jtp*q*Omega + U(2)) / P.Ix;
    dx(5) = ((P.Iz - P.Ix)*p*r + P.Jtp*p*Omega + U(3)) / P.Iy;
    dx(6) = ((P.Ix - P.Iy)*p*q + U(4)) / P.Iz;

    % --- 3. Position, repere inertiel : R = Rz*Ry*Rx ---
    Rx = [1 0 0;  0 cphi -sphi;  0 sphi cphi];
    Ry = [cth 0 sth;  0 1 0;  -sth 0 cth];
    Rz = [cpsi -spsi 0;  spsi cpsi 0;  0 0 1];
    R  = Rz*Ry*Rx;
    dx(7:9) = R * [u; v; w];

    % --- 4. Angles d'Euler : matrice T (singuliere a theta = +/-90 deg) ---
    T = [1, sphi*tan(theta), cphi*tan(theta);
         0, cphi, -sphi;
         0, sphi/cth, cphi/cth];
    dx(10:12) = T * [p; q; r];
end