% Evaluation du PID d'attitude : suivi de consigne et rejet de perturbations.
clear; clc; close all;

P = params();
P.wmax = 838;                  % rad/s (~8000 tr/min), HYPOTHESE moteur

G.Ts = 0.01;                   % s (100 Hz)
%       phi    theta   psi
G.Kp = [100;   100;    40  ]; 
G.Kd = [ 18;    18;    11  ]; 
G.Ki = [ 10;    10;     3  ]; 

d2r = pi/180;
noms = {'phi','theta','psi'};
amp  = [10; 10; 20];           % deg

%% 1. Echelons de consigne a t = 1 s
ref1  = @(t) amp*d2r * (t >= 1);
dist0 = @(t) [0; 0; 0];
S1 = sim_att(ref1, dist0, 8, P, G);

fprintf('--- Steps ---\n');
for i = 1:3
    y  = S1.x(9+i,:) / (amp(i)*d2r);          % reponse normalisee
    k0 = find(S1.t >= 1, 1);
    t10 = S1.t(find(y >= 0.1, 1));
    t90 = S1.t(find(y >= 0.9, 1));
    dep = max(0, (max(y) - 1)*100);
    khors = find(abs(y - 1) > 0.02, 1, 'last');
    ts = S1.t(min(khors+1, end)) - S1.t(k0);
    fprintf('%-5s : Rise Time %.2f s | Overshoot %.1f %% | Settling Time (2%) %.2f s\n', ...
        noms{i}, t90 - t10, dep, ts);
end

%% 2. Impulsion de moment perturbateur (0.5 s) en vol stationnaire
Md = [0.05; 0.05; 0.02];       % N.m
ref0  = @(t) [0; 0; 0];
dist2 = @(t) Md * (t >= 1 && t < 1.5);
S2 = sim_att(ref0, dist2, 8, P, G);

fprintf('\n--- Disturbances ---\n');
for i = 1:3
    y = S2.x(9+i,:) / d2r;
    khors = find(abs(y) > 0.5, 1, 'last');
    if isempty(khors)
        fprintf('%-5s : Maximum deviation %.2f deg | Remains within +/-0.5 deg\n', ...
                noms{i}, max(abs(y)));
    else
        fprintf('%-5s : Maximum deviation %.2f deg | Returns below 0.5 deg %.2f s after the disturbance ends\n', ...
                noms{i}, max(abs(y)), max(0, S2.t(min(khors+1, end)) - 1.5));
    end
end

%% 3. Suivi sinusoidal (0.25 Hz)
ref3 = @(t) [10; 10; 20]*d2r * sin(2*pi*0.25*t);
S3 = sim_att(ref3, dist0, 12, P, G);

fprintf('\n--- Sinusoidal Tracking (After 4 s) ---\n');
m = S3.t >= 4;
for i = 1:3
    err = (S3.ref(i,m) - S3.x(9+i,m)) / d2r;
    fprintf('%-5s : error RMS %.2f deg\n', noms{i}, sqrt(mean(err.^2)));
end

%% Courbes
res    = {S1, S2, S3};
titres = {'Steps', 'Disturbances', 'Sinusoidal Tracking'};
for s = 1:3
    S = res{s};
    figure('Name', titres{s});
    for i = 1:3
        subplot(3,1,i);
        plot(S.t, S.ref(i,:)/d2r, '--', S.t, S.x(9+i,:)/d2r); grid on;
        ylabel([noms{i} ' (deg)']);
        if i == 1, title(titres{s}); legend('Reference', 'Measured Response'); end
    end
    xlabel('t (s)');
end

figure('Name', 'Motors (steps)');
plot(S1.t, S1.w); grid on;
xlabel('t (s)'); ylabel('\omega (rad/s)');
legend('M1', 'M2', 'M3', 'M4');
