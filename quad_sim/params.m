function P = params()
% Parametres du drone (unites SI).
% Valeurs provisoires issues de la littérature.
% Ces valeurs seront remplacées bientôt par celles de la CAO de mon Catia
    P.g = 9.81;             % m/s^2
    P.m = 0.952;            % kg
    P.l = 0.2235;           % m, distance centre de gravite <-> axe moteur
    P.Ix = 13.215e-3;       % kg.m^2
    P.Iy = 12.522e-3;       % kg.m^2
    P.Iz = 23.527e-3;       % kg.m^2
    P.Jtp = 33.216e-6;      % kg.m^2, un ensemble tournant
    P.cT = 8.54858e-6;      % N.s^2   
    P.cQ = 0.016*P.cT;      % N.m.s^2
end
