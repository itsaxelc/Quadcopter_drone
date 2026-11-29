% Tests de validation de quad_dyn (Omega = 0, depart au repos, 1 s).
clear; clc;

P = params();
H = P.m*P.g;
m0 = 0.01;                           % petit moment, N.m
opts = odeset('RelTol',1e-8, 'AbsTol',1e-10);

noms = {'Stationnaire', 'Montee', 'Roulis', 'Tangage', 'Lacet'};
U = [H, 1.1*H, H,  H,  H;
     0, 0,     m0, 0,  0;
     0, 0,     0,  m0, 0;
     0, 0,     0,  0,  m0];

for k = 1:5
    f = @(t,x) quad_dyn(t, x, U(:,k), 0, P);
    [~, xs] = ode45(f, [0 1], zeros(12,1), opts);
    x = xs(end,:).';

    switch k
        case 1, ok = max(abs(x)) < 1e-6;
        case 2, ok = x(9) > 0.1;
        case 3, ok = x(10) > 0.1 && x(8) < -0.01;
        case 4, ok = x(11) > 0.1 && x(7) >  0.01;
        case 5, ok = x(12) > 0.1 && max(abs(x([1:5 7:11]))) < 1e-6;
    end

    if ok, res = 'OK'; else, res = 'ECHEC'; end
    fprintf('%-14s : %s\n', noms{k}, res);
end
