function [Ua, Omega, w] = motors(U, P)
% Mixeur avec saturation moteurs. Ua = efforts reellement produits.
% Configuration "+", M1 et M3 anti-horaires.
    kT = P.cT;  kL = P.cT*P.l;  kQ = P.cQ;
    M = [ kT  kT  kT  kT;
           0  kL   0 -kL;
         -kL   0  kL   0;
         -kQ  kQ -kQ  kQ];

    w2 = M \ U;
    w2 = min(max(w2, 0), P.wmax^2);       % limites physiques

    Ua = M*w2;
    w  = sqrt(w2);
    Omega = w(1) - w(2) + w(3) - w(4);
end
