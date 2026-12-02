
clear; clc; close all;

%% 1. Physical parameters
P = params();
P.wmax = 838;

%% 2. PID controller parameters
G.Ts = 0.01;
G.Kp = [100; 100; 40];
G.Kd = [18; 18; 11];
G.Ki = [10; 10; 3];

%% 3. Simulation conditions
Tf = 8;
Ts = G.Ts;
N = round(Tf/Ts);
t = (0:N)*Ts;

ref = @(t) [0; 0; 0];

Md = [0.05; 0.05; 0.02];
dist = @(t) Md * (t >= 1 && t < 1.5);

opts = odeset('RelTol',1e-6,'AbsTol',1e-8);

%% 4. OPEN-LOOP SIMULATION
% Constant control input: hover condition
U = [P.m*P.g; 0; 0; 0];

[Ua, Omega, w] = motors(U,P);

Sopen.t = t;
Sopen.x = zeros(12,N+1);

x = zeros(12,1);

for k = 1:N

    tk = t(k);

    % External disturbance
    Up = Ua + [0; dist(tk)];

    % System dynamics without feedback controller
    f = @(tt,xx) quad_dyn(tt,xx,Up,Omega,P);

    [~,xs] = ode45(f,[tk tk+Ts],x,opts);

    x = xs(end,:).';
    Sopen.x(:,k+1) = x;

end

%% 5. CLOSED-LOOP SIMULATION
% Same conditions and disturbance, with PID controller
Sclosed = sim_att(ref,dist,Tf,P,G);

%% 6. Attitude response comparison
names = {'Roll','Pitch','Yaw'};

figure('Name','Open-Loop vs Closed-Loop Comparison');

for i = 1:3

    subplot(3,1,i);

    plot(t,Sopen.x(9+i,:)*180/pi,...
        'r--','LineWidth',1.5);
    hold on;

    plot(t,Sclosed.x(9+i,:)*180/pi,...
        'b','LineWidth',1.5);

    % Disturbance start and end markers
    yl = ylim;
    plot([1 1],yl,'k:','LineWidth',1.2);
    plot([1.5 1.5],yl,'k:','LineWidth',1.2);
    ylim(yl);

    grid on;
    ylabel([names{i} ' (deg)']);

    if i == 1
        title('Attitude Response to External Disturbances');
        legend('Open Loop','Closed Loop',...
            'Disturbance Start','Disturbance End');
    end

end

xlabel('Time (s)');

%% 7. Maximum attitude deviation
fprintf('\n--- Maximum Attitude Deviation ---\n');

for i = 1:3

    e_open = max(abs(Sopen.x(9+i,:)))*180/pi;
    e_closed = max(abs(Sclosed.x(9+i,:)))*180/pi;

    fprintf('%-8s : Open Loop = %.2f deg | Closed Loop = %.2f deg\n',...
        names{i},e_open,e_closed);

end
