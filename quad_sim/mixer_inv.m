function [w, Omega] = mixer_inv(U, P)
% Bloc Omega(U) : configuration "+", M1 avant, M2 gauche, M3 arriere,
% M4 droite. M1 et M3 anti-horaires, M2 et M4 horaires (vus de dessus).
    a = U(1)/(4*P.cT);
    b = U(2)/(2*P.cT*P.l);
    c = U(3)/(2*P.cT*P.l);
    d = U(4)/(4*P.cQ);

    w2 = [a - c - d;
          a + b + d;
          a + c - d;
          a - b + d];

    if any(w2 < 0)
        error('mixer_inv: commandes U irrealisables (omega^2 negatif).');
    end

    w = sqrt(w2);                          % rad/s
    Omega = w(1) - w(2) + w(3) - w(4);     % rad/s
end
