function S = sim_att(reffun, distfun, Tf, P, G)
% Boucle fermee : PID a la periode Ts, plant integre par ode45.
% reffun(t) -> consigne d'angles [phi; theta; psi] (rad)
% distfun(t) -> moments perturbateurs [Mx; My; Mz] (N.m)
% Tf : durée totale de la simulation, en secondes.
% P = paramètres physiques du drone
% G = paramètres du contrôleur (Gains et configuration de commande)
    Ts = G.Ts;
    N = round(Tf/Ts);           % N:nombre d’itérations de la simulation
    S.t = (0:N)*Ts;
    S.x = zeros(12, N+1);
    S.ref = zeros(3, N+1);
    S.U = zeros(4, N+1);
    S.w = zeros(4, N+1);

    x  = zeros(12,1);
    ei = zeros(3,1);
    opts = odeset('RelTol',1e-6, 'AbsTol',1e-8);

    for k = 1:N+1
        tk  = S.t(k);
        ref = reffun(tk);
        [Ucmd, e] = pid_att(x, ref, ei, P, G);
        [Ua, Omega, w] = motors(Ucmd, P);

        S.x(:,k) = x;  S.ref(:,k) = ref;  S.U(:,k) = Ua;  S.w(:,k) = w;
        if k > N, break; end

        % Anti-windup : on gele l'integrale d'un axe dont la commande sature
        libre = abs(Ucmd(2:4) - Ua(2:4)) < 1e-9;
        ei = ei + libre.*e*Ts;

        Up = Ua + [0; distfun(tk)];
        f = @(t,xx) quad_dyn(t, xx, Up, Omega, P);
        [~, xs] = ode45(f, [tk, tk+Ts], x, opts);
        x = xs(end,:).';
    end
end
