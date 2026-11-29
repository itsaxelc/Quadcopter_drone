function [U, e] = pid_att(x, ref, ei, P, G)
% PID d'attitude. ref = [phi; theta; psi] en rad, ei = intégrale de l'érreur.
% Le terme dérivé agit sur la mesure (p, q, r) : pas de pic sur un echelon.
    ang  = x(10:12);
    rate = x(4:6);
    e = ref - ang;
    e(3) = atan2(sin(e(3)), cos(e(3)));   % érreur de lacet dans [-pi, pi]

    I = [P.Ix; P.Iy; P.Iz];
    M = I .* (G.Kp.*e + G.Ki.*ei - G.Kd.*rate);

    % Poussée : compense le poids quand le drone s'incline (bornée à 60 deg)
    U1 = P.m*P.g / max(cos(ang(1))*cos(ang(2)), 0.5);

    U = [U1; M];
end
