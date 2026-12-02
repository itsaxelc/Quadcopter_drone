% Simulation en boucle ouverte, U constant sur chaque pas Ts.
clear; clc; close all;

P  = params();
Ts = 0.1;                      % s
N  = 50;                       % nombre de pas
t  = (0:N)*Ts;

x = zeros(12,1);               % etat initial
hist = zeros(12, N+1);
hist(:,1) = x;
opts = odeset('RelTol',1e-8, 'AbsTol',1e-10);

for k = 1:N
    U = [1.05*P.m*P.g; 0; 0; 0];     % plus tard : sortie du controleur
    [~, Omega] = mixer_inv(U, P);

    f = @(tt,xx) quad_dyn(tt, xx, U, Omega, P);
    [~, xs] = ode45(f, [t(k) t(k+1)], x, opts);

    x = xs(end,:).';
    hist(:,k+1) = x;
end

figure;
noms = {'X (m)','Y (m)','Z (m)','\phi (rad)','\theta (rad)','\psi (rad)'};
for i = 1:6
    subplot(2,3,i);
    plot(t, hist(6+i,:)); grid on;
    xlabel('t (s)'); title(noms{i});
end
